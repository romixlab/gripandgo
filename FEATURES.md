# gripandgo features and roadmap

The single source of truth for what gripandgo does, what is broken and what is planned. [CHANGELOG.md](CHANGELOG.md) records what changed and when.

Status: ✅ done, 🚧 partial, 🐛 known bugs, 📋 planned, 💡 idea. IDs are stable: never renumbered or reused.

## Simulation (`SIM`)

- ✅ **SIM-1 cornering-physics**
  - Rigid-body chassis at 1 kHz: tyre load, static and kinetic friction, friction circle, sideslip, wall and post collisions.
  - The solver ticks every `physics_hz / sensor_hz` physics steps (rounded), counted in whole steps. A tick due at
    the end of a step is taken in that step, so an advance that ends on a tick holds its sensor sample.
  - An advance by a time keeps the part of a step left over for the next one, so frames of 1/60 s run the time asked.
    Stepping by whole steps (`advance_steps`, the step keys) takes exactly the steps asked.
  - Where: `crates/mm-core/src/physics/mod.rs`, `sim.rs`.
  - Tested: `the_solver_ticks_every_twentieth_physics_step_for_a_whole_run`,
    `after_l_to_a_sensor_tick_the_sensor_lanes_show_its_sample`, `frames_of_a_sixtieth_of_a_second_run_the_time_asked`.
- ✅ **SIM-2 cad-chassis**
  - STL and OBJ import: bounds, volume, centre of mass, yaw inertia, collision hull.
  - Where: `crates/mm-core/src/cad.rs`.
- ✅ **SIM-3 rangefinders**
  - Five raycast rangefinders at the sensor rate, with wall flags, IMU, encoders and odometry in the sensor packet.
  - Where: `crates/mm-core/src/sensor.rs`.
- ✅ **SIM-4 wire-weaver-contract**
  - The solver contract as a wire_weaver API with `ww_si` fixed-point quantities.
  - The solver serves `init`, `step` and its state; the simulator calls `step` each sensor tick and waits for the answer.
  - Each loaded solver runs in a process of its own over a local socket; the built-in demo and tests run in process.
  - Lengths name their quantity (`Length<Width>`, `Length<Distance>`); odometry positions are points from the maze's
    corner (`Position`). The wire carries the same integers.
  - Where: `crates/mm_api/src/lib.rs`, `sdk/rust/`, `crates/mm-core/src/solver/`, `crates/mm-launch/`,
    `crates/mm-solver-host/`; described in `docs/contract.md`.
  - Tested: `in_process_step_roundtrip`, `a_hung_solver_times_out`,
    `c_and_cpp_templates_run_through_the_solver_host`, the ABI layout test,
    `quantities_and_points_are_their_integers_on_the_wire`.
- 🚧 **SIM-5 tape-recording**
  - Runs recorded at full rate as eventfull runs on ww_tape: series, state, span and instant tracks, one project per sweep.
  - `mmsim run --record PATH` writes one run, `mmsim sweep --record PATH` one run per sweep point into one project.
  - Every track runs on the `sim` clock: nanoseconds from the start of the project's first run. At the defaults the
    physics series has a period of exactly 1 ms, the sensor and command series one of exactly 20 ms.
  - Track identities depend on names alone, so the runs of a sweep line up.
  - The runs of a project lie one after another on its time axis: run k starts where run k-1 ended plus the
    project's run gap (`TapeProject::with_run_gap`, 1 s unless set; `mmsim sweep --run-gap-s`). Each track is one
    lane across the runs; each run owns its own span alone: from its start to `RUN_TAIL` (0.25 s, where its sound's
    end beep rings) past its last step once it ends, to its last step when aborted, from its start on while it is
    written (`RecordedRun::end`). One run is recorded at a time: a second `begin` while one is open is refused. A reader takes a run's start from its setup item, so its
    `StepClock` gives ticks on the project's axis and seconds from the run's start. A reader in the recording
    process sees the run as it is written, up to `RunRecorder::flush`. Each flush moves the run's live edge
    (`RecordedRun::covered`, eventfull's `Store::covered`) to the newest step flushed.
  - Between two runs no lane draws: a line ends at its run's last sample, a bit row one period after it, and a state
    band (phase, status, drive mode, the setup) at its run's end. A run is put from its start on as it begins;
    as it ends, it is put over its own span and the first put is withdrawn.
  - Open: a ruler of time since each run's start; eventfull's ruler measures from the project's tick 0 or a
    pinned tick only.
  - Tracks: the physics state as f32 series with their exact_units unit, the sensor frame and the command as the
    contract's integers. Each series names its SI base unit (m/s, rad) and its type's scale of a stored number
    (1e-6 for µm/s). A viewer then writes values with SI prefixes. Phase, status and drive mode are state tracks,
    slipping and wall contact flagged spans.
    Cell, goal and run end are instants. A `physics.flags` series holds slipping and wall contact at every step.
    Its bits and the sensor frame's wall bits keep ww_tape bit summaries, so a zoomed-out digital lane reads no
    samples.
  - Every events item but the status line is a typed `shrink_wrap` value: the contract's `Cell` and `Phase`, and the
    run records of `mm-core`'s `record` module (`Maze` with its id, `Robot`, `Cad`, `Summary`, `DriveMode`, `RunEnd`), whose
    quantities are exact_units f32 in SI units. Each run carries the API bundles of `mm_api` and `mm-core`, each
    crate's own `source_bundle!()` with every definition in-line, so a reader sees each field by name from the run
    alone. Tapes whose setup tracks hold JSON no longer read.
  - The stored types are on a stable wire line: `mm_api` declares `w1.1`, `mm-core` `w2.1`. Each crate's
    `SOURCE_WIRE`, which `source_bundle!` reads from its manifest, names it, and every typed track states it.
    `RecordedRun::open` checks each typed track with ww_tape's `check_read`: any revision of this build's line reads,
    another line is refused with `ReadError::WireLine`, naming the track, the type and both versions. The tape
    states ww_tape's own line (`w2`, ww_tape 0.21.0); eventfull refuses projects written before it.
  - Each track hints its lane's colour family (eventfull TL-161), keyed by its label: motion for the physics series,
    sensors, commands, states for phase, status and drive mode, faults for slipping, wall contact and the physics
    flags. The setup, cells and run end keep the view's palette; a series' channels take consecutive shades.
  - `crates/mm-tape/tests/evolution.rs` compares both crates with their snapshots in `api_snapshots/` and fails on a
    change without the wire bump it needs. A release saves new snapshots with `WW_API_SAVE=1`; `just lint` refuses a
    change to a snapshot on main.
  - A run the solver ends with an error is kept, closed as aborted. The same run writes the same bytes.
  - A live project (`TapeProject::create_live`) gives each run an id of its own, so an app records one setup again
    and again.
  - A 140 s run of the C template is 5.3 MiB. Recording costs no wall time: the phase read rides in the step's round trip.
  - `RecordedRun` reads a run back, finished or still written. It gives the robot at any physics step: pose, speeds,
    grip, flags, wall hits and the status in force. It also gives the trail, first goal, maze, CAD model and summary.
    The sensor rays are cast again from the pose. The 2D renders, the CSV export (a row a physics step) and `mmsim replay TAPE`
    read the tape; a run without `--record` goes to an in-memory project. The 60 Hz frame list and the JSON replay
    are gone.
  - Where: `crates/mm-tape/` (`read.rs`), `crates/mm-core/src/record.rs`, `observe.rs`,
    `crates/mm-cli/src/main.rs` (`run_session`, `render_run`, `telemetry_csv`).
  - Tested: `a_recorded_run_reads_back_with_every_track_at_its_exact_period`,
    `two_recordings_of_one_run_are_the_same_bytes`, `the_runs_of_a_sweep_line_up_by_track_id`,
    `the_series_tracks_listed_are_those_a_run_holds` (each series' scale and base unit),
    `a_run_of_another_wire_line_is_refused_by_track`,
    `every_revision_of_the_line_reads_and_the_writer_refuses_a_design_line`,
    `stored_types_change_only_with_the_wire_bump_they_need`,
    `the_runs_of_a_project_lie_one_after_another_with_the_gap_between`,
    `a_recorded_sweep_lays_its_runs_one_after_another` (mm-cli),
    `no_lane_draws_in_the_gap_between_two_runs` (mm-gui),
    `a_file_the_store_will_not_open_is_not_called_a_refused_write`,
    `a_live_project_takes_one_setup_again_as_a_run_of_its_own`.
    Also `a_run_the_solver_ended_is_kept_aborted_with_what_it_holds`, `the_phase_read_with_a_step_is_the_one_after_it`,
    and a recorded 140 s C template run and 4-point sweep, read back.
    `every_step_reads_back_as_the_session_had_it`, `a_run_reads_back_while_it_is_written`,
    `the_live_edge_is_the_newest_step_flushed`,
    `a_step_is_the_tick_the_recorder_writes_and_back`, `every_typed_track_round_trips_through_a_tape`,
    `the_runs_bundles_name_the_fields_of_every_typed_track`, `every_typed_track_states_its_crates_wire_version`,
    `each_lane_takes_its_family_colour_keyed_by_its_track`.
- 📋 **SIM-6 sensor-resolution**
  - The robot profile sets each sensor's step: ToF, encoder counts per turn, gyroscope and accelerometer LSB.
  - The sensor model rounds readings to it, and the step into the API's Fixed values stays exact.
  - Open: everything; the simulator rounds to the contract's step (1 µm, 1 µrad) with nearest-even meanwhile.
- ✅ **SIM-7 typed-physics**
  - The physics engine and sensor model carry exact_units f32 quantities (`Fixed<_, One, f32>`) instead of suffixed
    f32 fields: same numbers, units checked by the compiler, spl `exact-units-quantity` findings gone from
    `physics/mod.rs` and `sensor.rs`.
  - Lengths name their quantity as the contract's do; positions are points from the maze's corner. Integrated and
    computed values are `MaybeNan`; the contract's edge refuses a NaN.
  - Lateral acceleration in g is in standard gravities (`Gravities`, exact_units' `StandardGravity`, g_n), not a
    bare ratio: the `physics.lateral_g` series and the summary's `peak_lateral_g` show as "0.16 g_n", unprefixed.
  - The formulas of a step run on the values' numbers: exact_units counts the radian as a dimension and has no
    trigonometry on its values.
  - The robot profile's TOML is unchanged. The session's settings and summary stay plain numbers; runs are kept
    on the tape (SIM-5).
  - Where: `crates/mm-core/src/quantity.rs`, `physics/mod.rs`, `sensor.rs`, `contract.rs`.
  - Tested: the workspace tests, `a_physics_rate_that_is_no_number_is_refused`; runs of the C, C++ and built-in
    solvers gave byte-identical CSV, replay and summary.
- ✅ **SIM-8 yaw-acceleration-limit**
  - The yaw acceleration has two bounds, and the lower one holds. The motors' force, half at each wheel, makes a
    couple of `max_motor_force_n * track / 2` across the track, and the body's yaw inertia turns that into the
    motor bound. The command's `accel` caps each wheel's rim acceleration, which bounds the yaw acceleration at
    `2 * accel / track`.
  - The bundled profiles' motor bounds: classic mouse 610 rad/s², featherweight racer 1234 rad/s², heavy prototype
    272 rad/s². At an `accel` of 5 m/s² the command bound is 138 to 176 rad/s²; a fixed 18 to 58 rad/s² clamp held
    before.
  - Speeding up and turning share each wheel's bounds (SIM-9).
  - The solver contract's `Robot` carries both numbers the motor bound comes from, as the physics uses them:
    `motor_force_max` (1 mN steps, at least 0.25 N) and `yaw_inertia` (1 g·mm² steps). C ABI version 3 has them
    as `motor_force_max_mn` and `yaw_inertia_g_mm2`; `micromouse_units.h` converts with `mm_from_nano`. A host on
    contract w1.0 sends neither, and a solver reads 0.
  - Where: `crates/mm-core/src/physics/mod.rs` (`step_vehicle_physics`, `RobotProfile::motor_force`, `yaw_inertia`),
    `contract.rs` (`config`).
  - Tested: `the_yaw_acceleration_limit_follows_motor_force_track_and_inertia`,
    `a_spin_reaches_its_yaw_rate_sooner_than_the_old_58_rad_per_s2_cap_allowed`,
    `the_config_carries_the_motor_force_and_yaw_inertia_the_physics_uses`, the ABI layout test,
    `c_conversions_match_exact_units`.
- ✅ **SIM-9 per-wheel-saturation**
  - The physics drives two wheels. Each wheel's motor gives up to half of `max_motor_force_n`, or 1.8 times that
    while it brakes against its own rolling. The command's `accel` caps each wheel's rim acceleration,
    `ax ± yaw_accel * track / 2`.
  - Speeding up and turning share each wheel. Where a wheel saturates, the turn comes first: it takes what it asks
    up to what the wheels give, and speeding up or slowing down gets what is left. A robot at its limit thus keeps
    its line and gains speed later.
  - The reference solver's runs with the classic mouse change by 7 ms at most: APEC 10.28 s to the goal, a 7.10 s
    fast run, over at 39.7 s; the maze of seed 2026 18.18 s, 11.04 s, 63.5 s. Neither hits a wall.
  - Where: `crates/mm-core/src/physics/mod.rs` (`share_wheels`, `wheel_force_bounds`, `step_vehicle_physics`).
  - Tested: `a_turn_while_speeding_up_takes_its_share_of_the_motors_first`,
    `the_commands_accel_caps_each_wheels_rim_and_the_turn_comes_first`,
    `the_yaw_acceleration_limit_follows_motor_force_track_and_inertia`.
- 🐛 **SIM-10 rolling-resistance-pushes**
  - Rolling resistance pushes the body forward instead of dragging it back. `f_roll`, the rolling resistance
    coefficient times the normal force in the direction of travel, is added to the force the motors are asked for,
    `fx_dem`. That force then accelerates the body whole: nothing takes `f_roll` off the body's own force.
  - A rolling robot thus gets `f_roll` more than its speed servo asks and loses no speed to its tyres. With the
    bundled profiles' coefficient of 0.015, `f_roll` is 14 mN for the classic mouse.
  - Fix: the body's force is the tyres' force less `f_roll`; the motors still pay for it within their bounds.
  - Where: `crates/mm-core/src/physics/mod.rs` (`step_vehicle_physics`: `f_roll` and `fx_dem` in step 3, `dvx_dt` in
    step 6).
- ✅ **SIM-11 maze-posts**
  - A post stands at every corner where cells meet, unless the maze leaves it out. `Maze::absent_posts` lists the
    posts a maze lacks, with no limit; no wall meets one, and a wall set later puts its posts back. Before, the
    simulator left out every post no wall met, the goal area's centre post included.
  - An ASCII `.maze` file marks an absent post with a space for its `+`; a `.toml` or `.json` maze lists
    `absent_posts`. A maze file that says nothing, and a generated maze, has every post.
  - The physics, the rangefinders and the 2D view meet the posts that stand. The tape's `record::Maze` (mm-core
    w1.1) and the solver contract's `Config::absent_posts` carry a flag for each post, one bit on the wire, in the
    order of `mm_api::post_index`. C has them as bits of `MmConfig::absent_posts`, room for a maze of 255 cells a
    side, and reads one with `mm_post_absent`.
  - The reference solver's runs with the classic mouse do not change: APEC 10.11 s to the goal, a 4.08 s fast run,
    over at 36.2 s; seed 2026 17.89 s, 5.82 s, 57.5 s. No hits or slips with any robot on the bundled mazes and
    seeds 1 to 40.
  - Where: `crates/mm-core/src/maze.rs` (`absent_posts`, `post_exists`, `from_ascii`, `to_ascii`, `validate`),
    `contract.rs` (`config`), `record.rs` (`Maze`).
  - Tested: `every_post_stands_unless_the_maze_says_it_does_not`,
    `test_maze_file_with_inconsistent_grid_is_rejected`, `the_c_config_carries_a_bit_for_each_post`, the ABI
    layout test (`mm_post_absent`).
- ✅ **SIM-12 maze-ids**
  - A generated maze has an id that gives it again on any machine: `g1-16x16-2026` is generator 1, 16 × 16 cells,
    seed 2026. A generated maze is named by its id. A change to how mazes are generated takes a new generator
    version; an id of a version the build lacks is refused.
  - `MazeId` reads an id with typed errors (`MazeIdError`): no id's shape, a part that is no number, an unknown
    generator, a side outside 4 to 64 cells. Space around a pasted id and the case of `g` and `x` do not matter.
  - A maze keeps its id until a wall changes; a maze from a file has none. The tape's `record::Maze` (mm-core w1.2)
    carries it as a `GeneratedMaze`, and a run read back has it.
  - Where: `crates/mm-core/src/maze_id.rs`, `maze.rs` (`generate_solvable`, `set_wall`), `record.rs`.
  - Tested: `an_id_round_trips_through_its_text`, `a_text_that_is_no_id_says_why`,
    `a_part_that_does_not_fit_says_which`, `the_same_id_gives_the_same_maze`,
    `every_typed_track_round_trips_through_a_tape`.
- ✅ **SIM-13 robot-acoustics**
  - A robot profile's `[acoustics]` table sets what the robot sounds like (SND-1). Each number names its unit; a
    value left out takes its default.

    | Key | Default | What |
    |---|---|---|
    | `wheel_radius_m` | 0.012 | The drive wheels' radius |
    | `pinion_teeth`, `spur_teeth` | 9, 40 | The gears from motor to wheel: the ratio is spur over pinion |
    | `pwm_hz` | 10000 | The motor drive's PWM frequency |
    | `fan_blades`, `fan_hz` | 7, 500 | The suction fan's blades and turns a second; only a robot with downforce has a fan |
    | `buzzer_hz` | 4000 | The buzzer's tone |
    | `motor_level`, `pwm_level`, `fan_level`, `scrub_level`, `knock_level`, `buzzer_level` | 1 each | A gain on each source; 0 mutes it |

  - The tape's `record::Robot` (mm-core w2.1) carries them as `record::Acoustics`. A run recorded before has none
    and sounds as the defaults. `RecordedRun::robot` gives a run's profile back; `RecordedRun::goals` gives every
    goal arrival.
  - Where: `crates/mm-core/src/record.rs` (`Acoustics`, `Robot`), `physics/mod.rs` (`RobotProfile`),
    `crates/mm-tape/src/read.rs`.
  - Tested: `a_profile_without_acoustics_sounds_as_the_defaults_and_its_table_sets_them`,
    `a_robot_record_gives_its_profile_back_and_an_old_one_the_default_acoustics`,
    `every_typed_track_round_trips_through_a_tape`, `stored_types_change_only_with_the_wire_bump_they_need`.
- ✅ **SIM-15 tyre-slip**
  - Once the tyres break their grip, each wheel's contact patch slips by the body's speed at the wheel less its rim's
    speed. A sticking patch pulls with up to its static grip; a sliding one pulls against its slip with its kinetic
    grip, half the normal load each. Below `SLIP_CORE` (0.02 m/s) the pull grows in proportion to the slip, so it
    does not chatter at zero slip.
  - Each step is implicit in the friction: three passes solve the body, the rims and the coefficients at the slip
    the step ends with. A motor holds its rim to the servo's acceleration while its force allows; past it, the rim
    spins as the push and the pull leave it. `PhysicsState::rim_left` and `rim_right` give the rims' speeds, which
    the encoders count.
  - In a slide the yaw servo sets the rims apart by what the patches' stiffness needs, at most 1 m per rad/s.
  - A power-over slide holds with the rims at the speed over the cosine of the slip angle. Held at 0.5, 0.8 and
    1.2 m/s (largest of 10 to 80 degrees in steps of 5): classic mouse 55, 55, 55; featherweight racer none (its
    grip never breaks at 0.5 m/s), 60, 55; heavy prototype 55, 50, 50. The model before held 25, 25, 20; none, 30,
    25; 20, 15, 15.
  - Gripping runs are bit for bit as before: `PhysicsState::fold_bits` folds a run's every step into a
    fingerprint, and the tests hold each gripping run's.
  - Where: `crates/mm-core/src/physics/`, the slide in `slide.rs`.
  - Tested: `a_gripping_drive_is_bit_for_bit_what_it_always_was` (each bundled robot), `blessed_runs` (the
    reference solver's gripping runs on the bundled mazes with each bundled robot),
    `wheels_spun_against_the_floor_pull_along_their_slip_with_kinetic_grip`,
    `full_power_on_a_slippery_floor_spins_the_wheels`, `a_sideways_slide_loses_energy_and_stops_at_its_kinetic_grip`,
    `a_robot_holds_a_power_over_slide_with_its_rims_at_speed_over_cosine`,
    `each_bundled_robot_holds_slides_of_50_degrees_or_more`.
- 📋 **SIM-16 libm-transcendentals**
  - The physics computes `sin_cos`, `atan2`, `powf` and `hypot` with the standard library, whose results may differ
    between platforms and toolchains. These calls go through `libm`, so a run is bit for bit the same everywhere.
  - Every blessed run and fingerprint changes once, in the same commit.
  - Where: `crates/mm-core/src/physics/`.

## Solvers (`SDK`)

- ✅ **SDK-1 c-abi-plugins**
  - C, C++ and Rust solvers compiled on the fly from source.
  - C and C++ solvers are shared libraries on `micromouse_api.h` (ABI version 4, fixed-point integers) in the solver host.
  - A Rust solver is a binary on `micromouse-sdk`.
  - Where: `sdk/`, `crates/mm-launch/`, `crates/mm-solver-host/`.
- ✅ **SDK-2 algorithm-name-lifetime**
  - The C++ wrapper keeps one solver instance for the library's lifetime, so `mm_algorithm_name` stays valid.
  - Where: `sdk/c/micromouse_cpp.hpp` `mm::instance`.
- ✅ **SDK-3 status-text-utf8-cut**
  - `mm_set_status` cuts a long status at a UTF-8 character boundary; the solver host refuses a status that is not
    UTF-8.
  - Tested: `c_status_helper_cuts_at_a_character_boundary` in `crates/mm-solver-host/src/tests.rs`.
- ✅ **SDK-4 staged-plugin-copies**
  - No staged copies: each load starts a fresh solver process, which removes its socket when it ends.
- ✅ **SDK-5 reference-solver**
  - A Rust reference solver that solves the maze, beside the templates, which do not. It maps walls from the
    rangefinders and flood-fills distances to the goal. It searches to the goal, returns to the start through
    unseen cells where that looks as short, then makes a fast run on the quickest known line: clothoid corners, a
    braking profile, up to 3 m/s on straights.
  - Corners and acceleration come from the robot the contract describes, with a margin. A corner uses 70 % of the
    yaw acceleration the wheels give, and 60 % of the tyres' static grip sideways. The wheels give the lower of two
    bounds: the command's, `2 * accel / track`, and the motors', a couple of `motor_force_max * track / 2` over the
    yaw inertia (SIM-8); without the motors' numbers, from a host on contract w1.0, the command's alone. The robot
    speeds up and brakes with at most 80 % of that grip.
  - At the fast run's `accel` of 5 m/s² the command's bound is the lower for every bundled robot, so no run
    changes: the classic mouse's motors give 610 rad/s², its command 157 rad/s².
  - With the classic mouse: APEC 10.11 s to the goal, a 6.45 s fast run, over at 38.6 s; seed 2026 17.89 s,
    9.96 s, 61.7 s. No wall hits, as before; the heavy prototype no longer slips or hits.
  - The fast run's line is planned whole on a half-cell lattice: diagonal straights through zig-zags, and turns
    of 45 degrees in and out of diagonals, 90 in one cell or over two, 90 between diagonals, 135 and 180. The
    robot's footprint, 8 mm larger, is swept along each move; every wall it touches must be seen open, and every
    post it touches must be one the maze lacks, as `Config::absent_posts` says (SIM-11). Dijkstra's algorithm over
    point, heading and speed picks the quickest plan, in about 15 ms.
  - With the classic mouse: APEC fast run 4.08 s, over at 36.2 s; seed 2026 5.82 s, 57.5 s. The search is
    unchanged. No hits or slips with any robot on the bundled mazes and seeds 1 to 40.
  - A library and a program over it. `mmsim` and `mmsim-gui` link the library as a built-in solver (SDK-6). The
    program shows how a solver ships on its own: `mmsim run --algo examples/reference_rust` builds and starts it.
  - Where: `examples/reference_rust/`, the planner in `src/plan.rs`.
  - Tested: `a_corner_plans_within_the_lower_of_the_command_and_the_motor_bound`,
    `the_motors_yaw_bound_is_their_couple_over_the_yaw_inertia`,
    `it_solves_the_apec_classic_maze_gripping_and_drifting`, `it_solves_a_random_maze_gripping_and_drifting` (search reaches the goal, the fast run
    is faster than the first arrival, no wall hits); `a_zig_zag_becomes_one_diagonal`,
    `an_l_becomes_a_two_cell_turn`, `a_room_without_its_centre_post_lets_a_faster_line_through`,
    `a_post_that_stands_keeps_the_line_off_it` (the planner on small mazes); all four bundled mazes with all three robots and 15 generated mazes by hand.
    `the_run_in_process_is_the_run_of_the_program`: a whole run served in process equals the run of the program.
    The summary, the answer at every tick and the pose at every physics step are the same.
- ✅ **SDK-7 kansei-drift**
  - The kansei solver, a solver of its own (`examples/kansei_rust`, crate `rust-kansei-solver`): the reference
    solver's search and planning through its library, with a fast run that drifts through the corners. The
    reference solver has no kansei option any more; its runs are bit for bit as before (`blessed_runs`).
  - Before the run, each corner is redrawn as a straight, an arc and a straight between the same ends, driven at
    the speed the kinetic grip holds on the arc. The body is to turn up to 20 degrees into the turn along the arc
    and back over its last part. The footprint so turned, 8 mm larger, must clear every wall and post; else the
    corner keeps the reference clothoid and grips.
  - The robot flicks where a drifted corner starts, holds the body's angle from the line while the tyres slide,
    keeps its line with its speed, and turns the body back along the line. It gives the corner's drift up when it
    slides 25 mm off the line or the slip passes 34 degrees, and grips to the corner's end. A slide that outlasts
    its corner is caught before the next corner drifts.
  - The solver reads only the contract: the robot's size, mass, yaw inertia, downforce, tyre friction and motors,
    odometry and `slipping`.
  - The slide's yaw acceleration, the kinetic grip on the weight and the downforce pulling the two ways half the
    track out over the yaw inertia, sets how the body turns in a slide: 251 rad/s² for the classic mouse, 128 for
    the heavy prototype, 526 for the featherweight racer. The body turns toward its planned angle at that times
    0.024 s per radian off: about 6 rad/s for the classic mouse; a faster turn overshoots and spins the robot.
  - Where the tyres break before the flick has turned the body, as the heavy prototype's do, the robot rises: it
    asks for the fastest turn from the line that the slide, at 0.3 of its yaw acceleration, still stops at the
    drift, allowing for a solver tick.
  - With the classic mouse: drifts of 18 to 34 degrees, no hits on the four bundled mazes and seeds 1 to 3;
    seed 6 touches a wall (1 step), seed 2026 slides to 31 degrees and touches walls (12 steps). The heavy
    prototype drifts to 21 degrees on APEC without hits, and touches a wall once on the Cornering Benchmark. The
    featherweight racer touches walls on all four (1 to 8 steps). Over the bundled mazes and seeds 1, 2, 3, 6 and
    2026 with the three robots, 73 hit steps in all (78 before the contract carried the applied grip, SDK-9).
    A kansei run that touches a wall here and there is accepted: drifting is for the show.
  - `mmsim run --algo kansei_rust` and "Rust Kansei Solver (drift)" in `mmsim-gui` run it built in (SDK-6);
    `mmsim run --algo examples/kansei_rust` builds and starts its program.
  - Where: `examples/kansei_rust/src/corner.rs` (the arcs), `src/stage.rs` (the stages), `src/lib.rs` (the
    driving); the reference solver's `FastRun` trait in `examples/reference_rust/src/lib.rs`.
  - Tested: `tests/it/drifts.rs` starts the solver's program through `mm-launch` on the bundled mazes and
    generated seeds: no hits, at least two drifts past 10 degrees, the largest past 15; unit tests of the arcs,
    the drift profile and the stages.
- ✅ **SDK-6 builtin-solvers**
  - The reference solver, the kansei solver (SDK-7) and the demo are built into `mmsim` and
    `mmsim-gui`: ready at once, with no build step.
    `micromouse-sdk`'s in-process server serves each in the simulator's process. The simulator calls it over the
    contract, as it calls a solver in a process of its own.
  - `mmsim run --algo reference_rust`, `--algo kansei_rust` and `--algo demo` run them; `mmsim algo list`
    lists them under "Built in".
    Solvers of the user's and the C, C++ and Rust templates are built from source and started as before.
  - `mmsim-gui` lists them in its solver list, marked built-in, after the private solvers and before the templates.
    A built-in solver's run starts at once, with no "Building and starting" step; with no private solvers the
    reference solver is the one selected at start. `mmsim-gui --algo reference_rust` selects it too.
  - Where: `crates/mm-builtin/` (the registry), `crates/mm-cli/src/main.rs` (`resolve_solver`, `algo_list`),
    `crates/mm-gui/src/presets.rs` (`SolverEntry`, `discover_algos`), `session.rs` (`Setup::start`),
    `panels.rs` (`solver_label`).
  - Tested: `every_builtin_serves_under_its_own_name_and_drives`,
    `a_builtin_solver_runs_in_process_with_nothing_to_build`, `the_algo_list_names_each_builtin_solver_under_built_in`,
    `the_builtin_solvers_are_listed_and_start_at_once`,
    `the_solver_list_offers_the_builtins_and_builds_only_the_templates`; a `--screenshot-after-sec` run of the
    reference solver.
- ✅ **SDK-8 solver-settings**
  - A solver declares settings: configuration a real robot could have too, such as whether it brakes in every cell,
    never simulator state. Each has a name, a type (a switch, a whole number, a choice or a `ww_si` quantity with
    its range), a default and a doc. The simulator reads them when it connects, sets them between runs, before
    `init`, and each run records the values it ran with (`run.settings`). A write during a run is refused `Busy`.
  - The contract's `settings` slot, a wire_weaver mount (contract w1.2), serves them; `end` ends a run. A Rust solver
    declares them as a wire_weaver API in a crate of its own and returns its server from
    `MicromouseSolver::settings`. A C or C++ solver describes a struct of its own with `MM_SETTING_` entries
    (ABI 4); the solver host serves it with wire_weaver's model-built module.
  - The reference solver's first setting, `per_cell_braking`, on by default: it brakes toward each cell's end, as
    before. Off, it keeps its speed up a straight.
  - Where: `crates/mm_api/` (the slot), `sdk/rust/src/settings.rs`, `sdk/c/micromouse_api.h` (`MM_SETTINGS`),
    `crates/mm-solver-host/src/settings/`, `crates/mm-core/src/solver/settings.rs`,
    `examples/reference_settings/`, `examples/reference_rust/src/settings.rs`, `crates/mm-tape/` (`run.settings`).
  - Tested: `a_solver_declares_its_settings_with_defaults_and_docs`, `a_setting_is_set_between_runs_and_read_back`,
    `a_write_during_a_run_is_refused_busy`, `a_wrong_name_or_value_is_refused_before_the_solver_sees_it`,
    `a_solver_without_settings_has_none` (a solver of an older contract); `c_and_cpp_templates_run_through_the_solver_host`
    (the C and C++ templates' settings through the real host); `the_model_has_a_property_per_field_named_without_its_unit`,
    `writes_go_to_the_struct_within_the_bounds`, `a_broken_table_is_refused_naming_the_setting`;
    `without_per_cell_braking_the_speed_holds_up_the_straight`, `with_per_cell_braking_the_speed_dips_at_each_cell`,
    `it_solves_the_mazes_without_per_cell_braking`; `a_run_reads_back_the_solver_settings_it_used`.
- ✅ **SDK-9 contract-downforce-grip**
  - The contract's robot carries its `downforce`, a suction fan's pull (contract w1.2, `MmRobot.downforce_mn`; 0
    from an older host). Its friction coefficients are the ones the physics applies at the robot's load, not the
    profile's: the heavy prototype's 0.52 is sent as 0.49.
  - The contract reads both where the physics does: `RobotProfile::effective_grip` and
    `RobotProfile::applied_downforce` in `crates/mm-core/src/physics.rs`. The reference and kansei solvers do not
    read the downforce yet: they plan with the coefficient times gravity, less grip than a robot with a fan has.
  - Where: `crates/mm_api/src/lib.rs` (`Robot`), `crates/mm-core/src/contract.rs` (`robot_build`).
  - Tested: `the_config_carries_the_grip_and_downforce_the_physics_applies`,
    `a_robot_from_a_w1_1_host_has_no_downforce_and_a_w1_1_solver_reads_the_rest`, `rust_mirror_matches_the_c_header`;
    the reference runs reblessed (`blessed_runs`): no hits, the heavy prototype about 2 % slower.
- 📋 **SDK-10 live-settings**
  - Change a setting during a run, from the form or a script. Needs: the solver reads a setting at each step, not
    only in `init`; the C solver host writes the struct between `mm_step` calls; `run.settings` records each change
    at its time; the form stays enabled while a run plays; the slot stops refusing writes `Busy`.

## Desktop app (`GUI`)

- ✅ **GUI-1 playback**
  - Play, pause, step, speed presets, timeline scrubbing, gradient trail, wall editor.
  - Play moves the cursor by each frame's own time on the wall clock, from the frame after the press: it never
    stands and never jumps by a guessed frame time. With sound, the cursor joins the sound heard without a step.
  - Where: `crates/mm-gui/src/main.rs`; `crates/mm-gui/src/panels.rs` (`advance_playback`, `moved_s`).
  - Tested: `play_after_a_pause_moves_the_replay_cursor_from_the_next_frame_by_its_time`,
    `play_after_a_pause_moves_the_live_cursor_from_the_next_frame_by_its_time`, frame by frame on an injected clock
    and a paced sound device.
- ✅ **GUI-2 egui-036**
  - eframe and egui 0.36 on wgpu, the version eventfull's timeline needs.
  - Where: `crates/mm-gui/src/main.rs` (`App::ui`, `Panel`).
  - Tested: `verify_egui_tessellation_has_zero_artifact_spikes_and_renders_walls`; a `--screenshot-after-sec` run.
- ✅ **GUI-4 algo-argument-ignored**
  - `mmsim-gui --algo PATH` starts with that solver selected: the solver list gets its entry.
  - A solver already listed is selected under its listed name, from `--algo` or Load alike. A new entry for a Rust
    crate takes the crate directory's name, not `Cargo.toml`.
  - Where: `crates/mm-gui/src/app.rs` (`new_in`), `presets.rs` (`select_solver`, `solver_file`).
  - Tested: `the_algo_argument_selects_that_solver`, `a_solver_path_takes_its_listed_name_or_its_crate_name`.
- ✅ **GUI-5 solver-launch-blocks-ui**
  - `mmsim-gui` builds and starts the selected solver (gcc, g++ or cargo) on a worker thread when a run starts. The
    window keeps drawing and shows the solver being built, then installs its session; a failure shows in the bottom
    bar's messages.
    A built-in solver (SDK-6) has nothing to build and starts on the UI thread at once.
  - Only the newest start is installed: a start requested while one runs supersedes it, and the stale session ends
    on its worker. The run begins on the tape when its session is installed.
  - Where: `crates/mm-gui/src/session.rs` (`Setup`, `Starter`), `worker.rs`, `app.rs` (`rebuild_simulation`,
    `take_started`).
  - Tested: `the_newest_start_is_the_one_installed`,
    `a_solver_to_build_starts_on_a_worker_and_its_run_begins_when_installed`; `--screenshot-after-sec` runs of the C
    template (trail at 8 s) and of the Rust template while it builds.
- ✅ **GUI-6 sensor-rate-stops-recording**
  - The sensor rate slider restarts the run at the new rate, playing or paused as before, when the slider is let go.
    The solver takes its step period once, at `init`, so a new rate takes a new run, and a new run on the tape.
  - Weight and grip apply to the run being played.
  - Where: `crates/mm-gui/src/app.rs` (`set_sensor_hz`), `panels.rs` (`robot_sliders`).
  - Tested: `a_new_sensor_rate_restarts_the_run_and_the_tape_takes_it`.
- ✅ **GUI-3 eventfull-timeline**
  - eventfull's timeline beside the maze view, its cursor and selection linked to the trail.
  - The app records every run it plays into one live eventfull project through `mm-tape`, each restart a run of its
    own. The project is in a temporary folder removed at exit, or at the new path `mmsim-gui --record PATH` names.
    Each run lies after the run before it, `--run-gap-s` apart (1 s unless given). The timeline numbers a marker
    at each run's start and draws every run; its ruler counts from the first run's start.
  - The gap between two runs folds into a narrow band on the ruler that gives its length (eventfull TL-50), from
    0.5 s on; a click on the band opens it. The timeline's gear switches folded and true time and sets the
    shortest gap that folds. The live run never folds at its live edge.
  - The maze view shows the run whose stretch holds the cursor: its maze, robot and trail, as the tape holds them.
    Live shows the newest run. Run time, first goal and the scrubber count from the run's own start. A step past an
    earlier run's end goes to the next run's start; a replay plays on over the gap into the next runs.
  - The timeline view (GUI-20) shows that project. It has the physics, sensor and command
    series with their units, the heading wrapping at ±π. It has the solver's phase and status and the drive mode
    as coloured bands, each state while it is in force. Every typed item shows its
    fields from the run's bundles, each quantity with its unit and prefix. It has the wall and contact flags as digital rows, the
    slipping and wall-contact spans, and the cells entered and goals reached by name.
  - The maze view draws from the tape at 1 kHz: the robot, rays, readouts and trail at any physics step. Time links
    both ways on the `sim` clock. A cursor put on the timeline pauses the run and stays at its tick; the view shows
    the step at or before it. While live, the cursor and the maze view stand at the tape's live edge, the tick up to
    which every track is written, so every lane holds a value at the cursor. A series lane whose last sample is
    older (sensors and commands, at the solver's tick) ends at that sample, and gives no age while its next sample
    is not yet due. Every frame draws each lane up to the store's newest sample: the timeline lays out in the
    frame (eventfull TL-181), and a new segment draws whole at once (TL-179). Step moves to the next sensor
    tick (20 ms at 50 Hz), where the sensor lanes show that tick's sample; Shift+Step and the scrubber move one physics
    step (1 ms). Step's tooltip says both and names the keys. As in a video editor, L steps forward and J
    back a sensor tick, Shift+L and Shift+J one physics step, and K plays and pauses; no shortcut acts while a text
    field has focus. The keys are the Run menu's actions (GUI-20).
  - The app drives the timeline's transport: it plays while the run plays, live or replaying the tape, and the
    cursor is its playhead. Follow keeps the cursor at the follow place (90 % of the window) while the run plays. A
    pan or scrub lets go of the view; play or the follow button takes it back, and it follows from that frame on.
  - Stepping keeps the cursor in view as play does: where follow holds the view, the cursor stays at the follow
    place. A view the person panned away stays where it is until a step puts the cursor in it; follow then takes the
    view back.
  - The time under the timeline's pointer is a ring on the trail, and a timeline selection draws its stretch of
    trail in white. The trail is thinned to the zoom, a point every 3 px.
  - Where: `crates/mm-gui/src/recording.rs`, `shown.rs` (the run read from the tape), `timeline/` (`link.rs` places
    and steps, `looks.rs` units and decoders), `app.rs` (`advance`, `step_tick`, `step_once`), `panels.rs` (`show_timeline`),
    `canvas.rs`.
  - Tested: `every_run_the_app_plays_is_a_run_of_its_tape`, `a_temporary_project_goes_with_its_folder_when_it_closes`,
    the `timeline::link` and `timeline::looks` tests, `the_app_renders_with_its_timeline_drawn_through_wgpu`
    (headless, on llvmpipe, paused at an arbitrary tick), `a_cursor_at_any_tick_shows_the_robot_of_that_tick`,
    `the_live_cursor_is_the_covered_edge_the_maze_view_shows`, `while_live_every_lane_holds_a_value_at_the_cursor`,
    `the_gap_between_two_runs_folds`,
    `a_step_moves_one_physics_step_along_the_tape_then_the_run_takes_one`,
    `a_step_moves_to_the_next_sensor_tick_along_the_tape_then_the_run_takes_it`,
    `l_and_j_step_a_sensor_tick_shift_a_physics_step_and_k_plays`, `a_key_typed_into_a_text_field_does_not_step`,
    `after_l_to_a_sensor_tick_the_sensor_lanes_show_its_sample`, `a_live_layout_draws_nothing_past_its_cursor`,
    `stepping_keeps_the_cursor_in_view_as_live_follow_does`, `while_live_no_series_lane_draws_past_the_live_line`,
    `a_restart_lies_after_the_run_before_it_and_the_cursor_shows_either`,
    `each_run_of_one_setup_is_a_run_of_the_project_kept_at_its_path`,
    `every_live_frame_draws_each_lane_s_newest_sample`,
    `play_or_the_follow_button_takes_a_view_moved_off_a_live_run_back`.
- ✅ **GUI-7 eventfull-theme**
  - The whole app takes eventfull's dark theme, so every view looks like the timeline (GUI-20). egui's visuals come from eventfull's `Colors::DARK`: surfaces, raised fills, hairlines and ink levels.
    The red accent marks the selection and a run playing live.
  - eventfull's IBM Plex Sans and JetBrains Mono are egui's proportional and monospace fonts, egui's own kept for the
    glyphs they lack.
  - The maze view draws neutral walls on eventfull's ground. The start and goal cells, robot and sensor rays take its
    category colours; slips and warnings take `error` and `warn`. The trail keeps its own gradients.
  - Where: `crates/mm-gui/src/theme.rs` (the one place colours come from), `panels.rs`, `canvas.rs`.
  - Tested: `verify_egui_tessellation_has_zero_artifact_spikes_and_renders_walls` (walls in the theme's colour),
    `the_app_renders_with_its_timeline_drawn_through_wgpu`; `--screenshot-after-sec` runs of the demo and the C
    template.

- ✅ **GUI-10 maze-ids**
  - The Maze view makes generated 16 × 16 mazes: Random takes a seed of 1 to 999999 from the system's entropy, and
    Next takes seeds 1, 2, 3, ... in order from the app's start, so a solver meets the same sequence every session.
  - Its id field shows the maze's id (SIM-12), with Copy to share it. An id typed or pasted in opens its
    maze on Enter or Open; one that does not read says why under the field. Copy is disabled, saying why, for a
    maze without an id. `mmsim-gui --maze` takes an id too.
  - Where: `crates/mm-gui/src/maze_ids.rs`, `panels.rs` (`maze_buttons`), `app.rs` (`new_in`).
  - Tested: `random_and_next_make_mazes_by_id_and_a_typed_id_opens_its_maze`.

- ✅ **GUI-12 cad-fields-from-the-bundle**
  - The CAD model's tooltip shows by the bundle's fields like the other records. eventfull scales a prefix by the
    unit's power: 61.3e-6 m³ shows as 61.30 cm³, the yaw inertia per kg in mm².
  - Where: `crates/mm-gui/src/timeline/looks.rs` (no decoder of its own).
  - Tested: `the_runs_bundles_name_the_fields_of_every_typed_track` (`crates/mm-tape/src/tests.rs`).

- ✅ **GUI-13 lanes-as-icons**
  - Lanes drawn as icons (eventfull TL-162, the lane menu's "Draw as") use the app's renderers: the heading as a
    needle, the position as the robot's pose in the maze's outline with its heading from `physics.heading`, the drive
    mode as its named state. A maze of another size re-sets the outline.
  - Where: `crates/mm-gui/src/timeline/looks.rs` (`tape_decoders`, `maze_bounds`), `timeline/mod.rs`.
  - Tested: `the_heading_pose_and_drive_mode_lanes_draw_as_icons` (`crates/mm-gui/src/tests.rs`).
- ✅ **GUI-19 lanes-start-paired**
  - The heading, pose and drive mode lanes start drawn as icons and data (eventfull TL-186): the GUI-13 icons in a
    row over the lane's data. The lane menu's "Draw as" sets any of them back; a lane the layout has keeps its form.
  - Where: `crates/mm-gui/src/timeline/looks.rs` (`PAIRED`, `pair_by_default`), `timeline/mod.rs`.
  - Tested: `the_heading_pose_and_drive_mode_lanes_start_paired` (`crates/mm-gui/src/tests.rs`).
- 📋 **GUI-15 compare-run-paths**
  - The maze view draws the paths of chosen runs over each other, so runs of one tape compare at a glance.
  - The person picks the runs, for example on the timeline's run markers; each path takes a colour of its own.
  - Open: everything; the maze view draws the run under the cursor alone (GUI-3).

- ✅ **GUI-8 telemetry-negative-zero**
  - The telemetry panel's cornering readout writes a value that rounds to zero without a sign: "slip 0°", not "slip -0°".
  - Where: `crates/mm-gui/src/panels.rs` (`cornering`, `rounded`).
  - Tested: `a_reading_that_rounds_to_zero_shows_no_sign`.

- ✅ **GUI-9 screenshot-after-run-end**
  - `mmsim-gui --screenshot-after-sec N PATH` takes the screenshot once the run is N s in, or once it stops short
    of that: at its end, after a solver failure or paused. Then the window closes.
  - Where: `crates/mm-gui/src/panels.rs` (`take_screenshot`).
  - Tested: `a_screenshot_due_after_the_run_ended_is_taken_at_its_end`.

- ✅ **GUI-14 live-run-sound**
  - `mmsim-gui` plays the robot's sound (SND-1) on the default sound device while a run plays: the tape's sound
    (SND-2), played by eventfull's sound-only player on `CpalOut`.
  - Live, the sound starts the live lag behind the tape's live edge and never passes it; past the restart lag behind,
    it starts the live lag behind again. A run younger than the live lag is quiet until it is that old. In replay
    the device's clock moves the place shown, the cursor with it.
  - Paused the sound is silent and stands at the cursor, so a scrub moves it and play goes on from there.
  - The bottom bar's Sound popover (GUI-20): its toggle mutes the sound and its slider sets the volume. Without a
    device, below 1x or after a device fault both are off, and their hover says why. Muted or quiet, the run plays
    on without sound.
  - Its Lag part sets the live lag (25 ms at start) and the restart lag (100 ms at start), each at most 2 s; the
    restart lag is never below the live lag.
  - The Lag part sets the sound device's period too (256 frames at start, 16 to 8192), which opens the device again,
    and says what the device runs at, what was asked when it differs, and the periods the device takes.
  - Open: a run's end beep live. Play stops as the run ends, before the sound reaches its end; the beep is heard in
    replay.
  - Where: `crates/mm-gui/src/sound.rs` (`SoundSettings`), `views/bar.rs` (`SoundPanel`).
  - Tested: `live_sound_plays_the_run_and_never_ahead_of_its_live_edge`,
    `live_sound_waits_at_the_run_start_until_it_can_keep_the_live_lag_behind_the_edge`,
    `a_replay_plays_the_tape_on_the_sound_clock_and_a_pause_is_silent`,
    `a_scrub_moves_the_sound_to_the_cursor_without_a_sound`,
    `muted_slower_than_1x_or_on_a_failed_device_the_sound_is_quiet_and_says_why`,
    `the_live_lag_settings_stay_within_2_s_and_the_restart_lag_at_or_above_the_lag`,
    `the_period_setting_stays_within_its_bounds`, `the_lag_settings_say_the_period_the_device_runs_at`, on a fake device
    and clock; `the_bottom_bar_s_sound_popover_sets_the_sound_and_says_why_it_is_off`.
- ✅ **GUI-17 sound-lanes**
  - The timeline draws each run's kept sound (SND-4), live and in replay: a lane for the mix and one for each part,
    hidden like any lane. Live they reach the edge like every other lane.
  - The Sound popover's Kept part: Keep the sound and With its parts (from the next run on; parts off while the sound
    is not kept, its hover says why), and At most, the bound in MiB (512 at start, 1 to 16384), which applies at
    once. It shows what is held and how much of the oldest was let go; past the bound the oldest lanes start later
    and their replay is made again from the tape.
  - The sound is kept at the device's rate, 48 kHz without one.
  - Where: `crates/mm-gui/src/views/bar.rs` (`SoundPanel::kept`), `recording.rs` (`KeepSound`), `timeline/looks.rs`.
  - Tested: `the_sound_lanes_come_live_and_grow`, `the_sound_lane_holds_the_samples_heard`,
    `the_kept_sound_stays_within_its_bound`, `while_live_every_lane_holds_a_value_at_the_cursor`,
    `while_live_no_series_lane_draws_past_the_live_line`.
- ✅ **GUI-20 tiles**
  - The window is a `ve_app` shell: the top bar with File, View, Windows, Help and Run, the bottom bar with the
    messages, and tiles of the app's views the person arranges, resizes, tabs, closes and opens again from View →
    Open widget or a tab bar's + button.
  - The views: Maze view, Timeline and Telemetry (group Run); Maze, Robot, Solver and Display (group Setup). A closed view keeps its state; opened again, it shows as it was, in one tab only.
  - At start the timeline spans the full width at the bottom, the maze view over it in the middle, the Setup views
    as tabs on its left and Telemetry on its right. View → Reset layout brings it back.
  - The layout and the shell's settings are kept across starts in eframe's storage. A layout saved by an app with
    other views (the Playback and Sound views before the bottom bar held their controls) opens as the default.
  - The timeline's layout is kept beside it, one for every tape since lanes are keyed by track identity: the lanes and
    their looks, the groups, the window and the follow style. It is stored as eventfull's `wire_weaver` bytes under
    their wire version. One of another wire line, or damaged, starts from the default, and the bottom bar says so.
    A lane a loaded layout holds keeps its form; one it does not hold starts as the app sets it (GUI-19).
  - The bottom bar holds the run's controls: Play or Pause, Reset, Step (Shift+click: one physics step), the
    speed's choice (the presets 0.25x to 10x and any speed the keys set), Position with the scrubber, the run time
    and the run's length, and Sound (GUI-14, GUI-17) with its settings. Each says what it does and its keys.
  - Play, reset, steps and speed are actions of the Run menu with their keys; they are disabled, saying why, while
    a file dialog is open. A message the app has for the person goes to the bottom bar. The light theme is off,
    saying why: the app draws in eventfull's dark look only.
  - Where: `crates/mm-gui/src/views/mod.rs` (`save_state`), `views/bar.rs` (the bottom bar's controls), `app.rs`
    (`save`), `timeline/saved.rs`, `panels.rs` (`render_ui`).
  - Tested: `the_default_layout_shows_every_view`, `a_closed_view_opens_again_as_it_was`,
    `the_layout_is_kept_across_a_restart`, `a_layout_saved_with_the_playback_and_sound_views_opens_as_the_default`,
    `the_bottom_bar_plays_steps_and_resets_the_run`, `the_bottom_bar_sets_the_speed_and_shows_the_speed_a_key_set`,
    `the_bottom_bar_s_scrubber_puts_the_run_at_a_step`, `the_timeline_layout_is_kept_across_a_restart`,
    `a_damaged_saved_layout_starts_from_the_default_and_says_so_once`, the `timeline::saved` tests, and the app's
    other tests in the shell.
- ✅ **GUI-18 solver-settings-form**
  - The Solver view's "Solver settings" form, built from what the solver declares (SDK-8): a checkbox for a switch,
    a list for a choice, a field with its unit for a number; each name's hover gives the setting's doc, and Reset
    goes back to the default. The form changes values between runs: while a run plays it is disabled, with a hint;
    paused, a change restarts the run with the new values. `mmsim-gui --algo NAME` selects the solver.
  - Where: `crates/mm-gui/src/panels.rs` (`settings_form`, `setting_widget`), `session.rs`, `views/mod.rs` (Solver).
  - Tested: `the_settings_form_shows_the_solver_s_settings_and_a_change_restarts_with_it`, through the accessibility
    tree.
- 📋 **GUI-21 run-with-recorded-settings**
  - Start a run with the settings a recorded run used (`run.settings`), from the replay of that run.

## CLI (`CLI`)

- ✅ **CLI-1 mmsim**
  - Headless runs, PNG and SVG renders, CSV and JSON exports, weight and traction sweeps, maze and project tools.
  - Where: `crates/mm-cli/src/main.rs`.
- ✅ **CLI-2 csv-rate**
  - `mmsim run --export-csv` writes a row every physics step; `--csv-hz N` thins it to the physics step nearest each
    1/N s. N must be above 0 and at most the physics rate; anything else is refused before the run.
  - Where: `crates/mm-cli/src/main.rs` (`CsvRate`, `telemetry_csv`).
  - Tested: `a_csv_rate_of_none_or_past_the_physics_rate_is_refused`,
    `a_thinned_csv_has_a_row_at_the_step_nearest_each_period`, `the_csv_export_keeps_a_row_a_step_unless_thinned`.
- ✅ **CLI-3 maze-id-argument**
  - `mmsim run --maze ID` runs the generated maze of a maze id (SIM-12), such as `g1-16x16-2026`, where no maze
    file has that name; the other commands that take a maze do too. A name that is neither says why the id does
    not read.
  - Where: `crates/mm-cli/src/main.rs` (`resolve_maze`).
  - Tested: `a_maze_id_runs_its_generated_maze`, through the binary.
- ✅ **CLI-4 version-names-commit**
  - `mmsim --version` and `mmsim-gui --version` (or `-V`) print the version, the git SHA, `-dirty` with local
    changes, and the commit's time: `mmsim 0.2.0 (a1b2c3d, commit 5 Dec 2026 18:20 UTC)`. SHA and time are
    `unknown` without git. `mmsim-gui` answers `--version` and `--help` without opening a window.
  - Where: `build-info/build.rs` (both crates' build script), `crates/mm-cli/src/main.rs`,
    `crates/mm-gui/src/main.rs`.
  - Tested: `the_version_names_the_commit` (both binaries), `help_prints_the_usage`.
- ✅ **CLI-5 run-audio**
  - `mmsim run --audio PATH.wav` writes the robot's sound, synthesized from the run (SND-1), as 48 kHz 16-bit mono
    WAV, to its end beep's end 0.25 s past its last step. The run is read from its tape: the `--record` file, else
    one in memory.
  - Where: `crates/mm-cli/src/main.rs`, `crates/mm-sound/src/wav.rs`.
  - Tested: `audio_writes_the_runs_sound_to_a_wav_file`, through the binary.
- ✅ **CLI-6 solver-settings**
  - `mmsim algo settings SOLVER` lists a solver's settings, with type, range, default and doc (`--json` too).
    `mmsim run --set NAME=VALUE` sets one for the run, a quantity with or without its unit (`0.7 m/s`); a wrong name
    or value is refused before the run, naming the settings there are. The summary lists the values the run used.
    `mmsim sweep --set NAME=VALUE` sets one for every run of the sweep.
  - Where: `crates/mm-cli/src/main.rs` (`apply_settings`, `settings_text`).
  - Tested: `a_setting_set_on_the_command_line_is_the_one_the_run_records`, through the binary.
- 📋 **CLI-7 sweep-settings**
  - `mmsim sweep --vary NAME=A,B,...` runs each value of a solver setting (SDK-8), as the weight and traction sweeps do.
## Sound (`SND`)

- ✅ **SND-1 run-sound-synthesis**
  - `mm-sound` synthesizes the robot's sound from a recorded run, without samples. Each source follows what the
    physics recorded at each step, interpolated to the sound's rate, 48 kHz unless asked for another:

    | Source | Driven by |
    |---|---|
    | Gear whine, per wheel | Wheel speed sets the gear-mesh frequency (wheel turns a second times `spur_teeth`); motor current, from the body's acceleration and turn, sets its loudness |
    | PWM tone | `pwm_hz`, louder at a higher duty |
    | Suction fan | Blade-pass whine at `fan_blades` times `fan_hz`; only a robot with downforce has a fan |
    | Tyre scrub | Band-passed noise only while a tyre slides, louder at a larger slip angle and sideways speed |
    | Wall knock | A damped resonator struck where a wall contact begins, harder at a faster impact |
    | Buzzer | Beeps at the run's start, twice at each goal arrival, and a long one for 0.25 s after its last step |

  - Oscillators carry a few harmonics and a slight deterministic drift; a small room reverb and a soft limiter end
    the mix. A run sounds the same bits every time. A robot standing still without a fan is silent.
  - The sound covers the run's own steps, from its first to its last, and once the run ended its end beep, 0.25 s
    past its last step (`RUN_TAIL`), wherever the run lies on the project's clock. An aborted run has no end beep. `RunSound::stream(step)` starts at any step; `write_wav` writes a whole run as 16-bit mono WAV.
  - `RunSound::at_rate` makes the sound at another rate; `RunStream::read_on` takes in the steps a run still
    written has added, its sources' state kept.
  - Where: `crates/mm-sound/`.
  - Tested: `the_whine_follows_the_wheel_speed` (Goertzel peak at the mesh frequency),
    `at_another_rate_the_whine_sounds_at_the_same_pitch`,
    `a_robot_standing_still_is_silent`, `a_wall_contact_knocks_at_its_step_harder_at_a_faster_impact`,
    `the_tyres_scrub_only_while_they_slide`, `the_buzzer_beeps_at_the_start_and_twice_at_a_goal`,
    `a_recorded_run_sounds_from_its_first_step_to_its_end_beep_past_its_last`,
    `a_run_writes_to_a_wav_file_that_reads_back`.
- ✅ **SND-2 tape-sound**
  - `TapeSound` is the sound of a tape's runs along its time axis as an eventfull `SoundRead`: each run from its
    start, silence before the first run and between two, the end after the last. It makes the sound at the shape
    a player asks for, its one channel copied to each, scaled by a `Loudness` the host turns while it plays.
  - The host lists the runs and their starts (`TapeRuns`). A run still written sounds up to its newest step and
    reads on as it grows, the same sound as read at once; the end beep follows once the run ended.
  - Where: `crates/mm-sound/src/tape.rs`.
  - It keeps at most 8 runs open, the one opened longest ago closed first.
  - Tested: `each_run_sounds_at_its_start_with_silence_between_and_none_after`,
    `more_runs_than_stay_open_each_sound_where_they_lie_read_again`,
    `loudness_scales_the_sound_and_a_tick_inside_a_run_starts_there`,
    `a_run_still_written_reads_on_as_it_grows_as_if_read_at_once`.
- ✅ **SND-4 kept-run-sound**
  - `SoundKeeper` makes a run's sound as the run is recorded and keeps it as tracks of the run: `sound.mix`, as
    heard, and with its parts `sound.motors`, `sound.tyres`, `sound.fan`, `sound.walls`, `sound.buzzer`. Each is an
    `f32` series at the player's rate on the run's clock, kept in memory only (eventfull `SeriesChain::Memory`), never
    written to the file; read as any track (`RecordedRun::kept`, `kept_samples`).
  - Each sample goes in as soon as its step is recorded, up to the newest step: the end beep starts after the last
    step, so nothing to come changes a sample made. At the run's end the end beep follows. A live player waits at
    the kept end while the run is written.
  - `TapeSound` plays the kept samples, so what is heard is what the lanes hold; it makes the sound itself where
    none is kept, the bound let it go or the rate differs.
  - One bound holds the kept tracks of every run: past it the oldest pieces go. Release, 60 frames a second: 0.36 ms
    a frame for the mix, 0.43 ms with its parts; 15 MiB a minute for the mix, 90 MiB with its parts.
  - Where: `crates/mm-sound/src/keep.rs`; `crates/mm-tape/src/read.rs` (`KeptSeries`); `lib.rs` (`keep_series`).
  - Tested: `the_kept_mix_is_the_runs_sound_each_part_beside_it`, `without_its_parts_a_run_keeps_the_mix_alone`,
    `a_straight_run_plays_live_and_again_as_made_at_once_across_chunk_seals`,
    `kept_tracks_reach_the_newest_step_during_a_live_run`,
    `past_the_bound_the_oldest_kept_sound_goes_and_plays_made_again`.

## Documentation (`DOC`)

- 📋 **DOC-1 book**
  - A Zensical book: getting started, writing a solver in C, C++ or Rust, the contract, the physics model, the tools.
  - It replaces `docs/slide_deck.md`, `docs/slide_deck.html` and `docs/Micromouse_Simulator_Guide.pptx`;
    `docs/contract.md` becomes a chapter.
  - Open: everything; the slide deck and the PowerPoint guide stay as they are until then.
