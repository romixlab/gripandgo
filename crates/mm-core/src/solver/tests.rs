use super::*;
use mm_api::{Cell, Command, Imu, Odometry, Phase, Ranges, Robot, Speed, Walls};
use wire_weaver::shrink_wrap::{DeserializeShrinkWrapOwned as _, SerializeShrinkWrapOwned as _};
use wire_weaver_client::ww_self::{ApiBundleOwned, ApiLevelLocationOwned};
use ww_device::mount::{ModelModule, PropertyRefusal, PropertyTable};

/// Echoes the tick back as a speed, refuses a 1-cell maze, returns from tick 3, faults on tick 7 and talks too much on
/// tick 8.
struct Echo {
    phase: Phase,
}

impl MicromouseSolver for Echo {
    fn name(&self) -> &'static str {
        "Echo"
    }

    fn init(&mut self, config: &ConfigOwned) -> Result<(), SolverFault> {
        if config.maze_width == 1 {
            return Err(SolverFault::Unsupported);
        }
        self.phase = Phase::Exploring;
        Ok(())
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<ReplyOwned, SolverFault> {
        if frame.tick == 3 {
            self.phase = Phase::Returning;
        }
        match frame.tick {
            7 => Err(SolverFault::BadAnswer),
            8 => Ok(ReplyOwned {
                command: Command::Stop,
                status: "x".repeat(STATUS_LEN_MAX + 1),
            }),
            tick => Ok(ReplyOwned {
                command: Command::Wheels {
                    left: Speed::bounded(i32::try_from(tick).unwrap()),
                    right: Speed::bounded(-1),
                    accel: mm_api::Acceleration::bounded(0),
                },
                status: format!("tick {tick}"),
            }),
        }
    }

    fn phase(&self) -> Phase {
        self.phase
    }
}

/// [Echo] with the reference solver's one setting, `per_cell_braking`, served from a table of its own.
struct Braking {
    echo: Echo,
    settings: ModelModule<OneSwitch>,
}

/// One `bool` property, id 0.
struct OneSwitch(bool);

impl PropertyTable for OneSwitch {
    fn read(&self, id: u32, out: &mut Vec<u8>) -> Result<(), PropertyRefusal> {
        if id != 0 {
            return Err(PropertyRefusal::Unimplemented);
        }
        out.extend(self.0.to_ww_bytes_owned().unwrap());
        Ok(())
    }

    fn write(&mut self, id: u32, value: &[u8]) -> Result<(), PropertyRefusal> {
        if id != 0 {
            return Err(PropertyRefusal::Unimplemented);
        }
        self.0 = bool::from_ww_bytes_owned(value)
            .ok()
            .ok_or(PropertyRefusal::Undecodable)?;
        Ok(())
    }
}

impl Braking {
    fn new() -> Self {
        // the source bundle's root names the API's trait, whose level a model's root holds itself
        let mut model =
            ApiBundleOwned::from_ww_bytes_owned(rust_reference_settings::SOURCE_BUNDLE).unwrap();
        let Some(ApiLevelLocationOwned::InLine { level, .. }) = model.traits.pop() else {
            panic!("the settings API's trait is in-line");
        };
        model.root.items = level.items;
        Self {
            echo: Echo { phase: Phase::Idle },
            settings: ModelModule::new(model, OneSwitch(true)).unwrap(),
        }
    }
}

impl MicromouseSolver for Braking {
    fn name(&self) -> &'static str {
        "Braking"
    }

    fn init(&mut self, config: &ConfigOwned) -> Result<(), SolverFault> {
        self.echo.init(config)
    }

    fn step(&mut self, frame: &SensorFrame) -> Result<ReplyOwned, SolverFault> {
        self.echo.step(frame)
    }

    fn settings(&mut self) -> Option<&mut dyn micromouse_sdk::settings::Module> {
        Some(&mut self.settings)
    }
}

fn config(maze_width: u8) -> ConfigOwned {
    ConfigOwned {
        maze_width,
        maze_height: 16,
        cell_size: mm_api::Length::bounded(180_000),
        wall_thickness: mm_api::Length::bounded(12_000),
        step_period: mm_api::Period::bounded(20_000),
        start: Cell { col: 0, row: 0 },
        goals: vec![Cell { col: 7, row: 7 }],
        robot: Robot {
            length: mm_api::Length::bounded(0),
            width: mm_api::Length::bounded(0),
            wheel_track: mm_api::Length::bounded(0),
            wheelbase: mm_api::Length::bounded(0),
            mass: mm_api::Mass::bounded(100_000),
            mu_static: mm_api::Friction::bounded(1_000),
            mu_kinetic: mm_api::Friction::bounded(800),
            motor_force_max: mm_api::Force::bounded(1_350),
            yaw_inertia: mm_api::MomentOfInertia::bounded(120_000),
            downforce: mm_api::Force::bounded(0),
        },
        absent_posts: Vec::new(),
    }
}

fn frame(tick: u32) -> SensorFrame {
    let zero = mm_api::Length::bounded(0);
    let travelled = mm_api::Length::bounded(0);
    let corner = mm_api::Position::from_raw(0);
    SensorFrame {
        tick,
        time: mm_api::Time::bounded(u64::from(tick) * 20_000),
        ranges: Ranges {
            front: zero,
            front_left: zero,
            front_right: zero,
            left: zero,
            right: zero,
        },
        walls: Walls {
            front: false,
            left: false,
            right: false,
            front_left: false,
            front_right: false,
        },
        imu: Imu {
            yaw: mm_api::Angle::bounded(0),
            yaw_rate: mm_api::YawRate::bounded(0),
            accel_long: mm_api::Acceleration::bounded(0),
            accel_lat: mm_api::Acceleration::bounded(0),
        },
        odometry: Odometry {
            left: travelled,
            right: travelled,
            forward_speed: Speed::bounded(0),
            lateral_speed: Speed::bounded(0),
            x: corner,
            y: corner,
            cell: Cell { col: 0, row: 0 },
        },
        slipping: false,
        wall_contact: false,
        in_goal: false,
    }
}

#[test]
fn in_process_step_roundtrip() {
    let mut link = SolverLink::in_process(Echo { phase: Phase::Idle }).unwrap();
    assert_eq!(link.name(), "Echo");
    link.init(config(16)).unwrap();
    for tick in 0..5 {
        let reply = link.step(frame(tick)).unwrap();
        assert_eq!(reply.status, format!("tick {tick}"));
        let Command::Wheels { left, right, .. } = reply.command else {
            panic!("expected Wheels, got {:?}", reply.command);
        };
        assert_eq!(left.get(), i32::try_from(tick).unwrap());
        assert_eq!(right.get(), -1);
    }
}

#[test]
fn the_phase_read_with_a_step_is_the_one_after_it() {
    let mut link = SolverLink::in_process(Echo { phase: Phase::Idle }).unwrap();
    link.init(config(16)).unwrap();
    let phases: Vec<Phase> = (0..5)
        .map(|tick| link.step_and_phase(frame(tick)).unwrap().1)
        .collect();
    let (explore, back) = (Phase::Exploring, Phase::Returning);
    assert_eq!(phases, [explore, explore, explore, back, back]);
}

#[test]
fn faults_reach_the_simulator_typed() {
    let mut link = SolverLink::in_process(Echo { phase: Phase::Idle }).unwrap();
    assert!(matches!(
        link.init(config(1)),
        Err(SolverError::Fault(SolverFault::Unsupported))
    ));
    link.init(config(16)).unwrap();
    assert!(matches!(
        link.step(frame(7)),
        Err(SolverError::Fault(SolverFault::BadAnswer))
    ));
    assert!(matches!(
        link.step(frame(8)),
        Err(SolverError::StatusTooLong(len)) if len == STATUS_LEN_MAX + 1
    ));
}

/// Answers the first call, then never again.
struct Hangs;

impl MicromouseSolver for Hangs {
    fn name(&self) -> &'static str {
        "Hangs"
    }

    fn init(&mut self, _config: &ConfigOwned) -> Result<(), SolverFault> {
        Ok(())
    }

    fn step(&mut self, _frame: &SensorFrame) -> Result<ReplyOwned, SolverFault> {
        std::thread::sleep(Duration::from_millis(CALL_TIME_MS_MAX + 500));
        Ok(ReplyOwned {
            command: Command::Stop,
            status: String::new(),
        })
    }
}

#[test]
fn a_hung_solver_times_out() {
    let mut link = SolverLink::in_process(Hangs).unwrap();
    link.init(config(16)).unwrap();
    let started = std::time::Instant::now();
    assert!(matches!(link.step(frame(0)), Err(SolverError::Call(_))));
    assert!(started.elapsed() < Duration::from_millis(CALL_TIME_MS_MAX + 400));
}

#[test]
fn an_in_process_solver_takes_a_connection_at_once() {
    // the client connects right after the server is spawned: the path must be listened on by then
    for _ in 0..50 {
        SolverLink::in_process(Echo { phase: Phase::Idle }).unwrap();
    }
}

#[test]
fn a_solver_declares_its_settings_with_defaults_and_docs() {
    let link = SolverLink::in_process(Braking::new()).unwrap();
    let settings = link.settings().unwrap().all();
    let [braking] = settings else {
        panic!("one setting, not {settings:?}");
    };
    assert_eq!(braking.name, "per_cell_braking", "the API's property");
    assert_eq!(braking.kind, SettingKind::Switch, "a bool is a switch");
    assert_eq!(braking.default, "true", "read at connect");
    assert!(
        braking.doc.starts_with("Brake for every cell"),
        "{}",
        braking.doc
    );
    assert!(
        !braking.doc.contains('\n'),
        "a paragraph is one line: {}",
        braking.doc
    );
}

#[test]
fn a_setting_is_set_between_runs_and_read_back() {
    let mut link = SolverLink::in_process(Braking::new()).unwrap();
    link.set("per_cell_braking", "false").unwrap();
    link.init(config(16)).unwrap();
    // a set during a run ends it first
    link.set("per_cell_braking", "true").unwrap();
    link.set("per_cell_braking", "false").unwrap();
    let values = link.setting_values().unwrap();
    assert_eq!(
        values,
        [SettingValue {
            name: "per_cell_braking".to_owned(),
            value: "false".to_owned(),
        }],
        "the last set before the run"
    );
}

#[test]
fn a_write_during_a_run_is_refused_busy() {
    let mut link = SolverLink::in_process(Braking::new()).unwrap();
    link.init(config(16)).unwrap();
    let settings = link.settings.as_ref().unwrap();
    let refused = {
        let _entered = link.runtime.enter();
        settings
            .write_text("per_cell_braking", "false", call_time_max())
            .unwrap_err()
    };
    assert!(refused.to_string().contains("Busy"), "{refused}");
    assert_eq!(
        link.setting_values().unwrap(),
        [SettingValue {
            name: "per_cell_braking".to_owned(),
            value: "true".to_owned(),
        }],
        "the run keeps its value"
    );
    link.end().unwrap();
    let _entered = link.runtime.enter();
    link.settings
        .as_ref()
        .unwrap()
        .write_text("per_cell_braking", "false", call_time_max())
        .unwrap();
}

#[test]
fn a_wrong_name_or_value_is_refused_before_the_solver_sees_it() {
    let mut link = SolverLink::in_process(Braking::new()).unwrap();
    let unknown = link.set("braking", "false").unwrap_err().to_string();
    assert!(
        unknown.contains("no setting `braking`; it has per_cell_braking"),
        "{unknown}"
    );
    let bad = link
        .set("per_cell_braking", "sometimes")
        .unwrap_err()
        .to_string();
    assert!(
        bad.contains("`sometimes` is not a value of setting `per_cell_braking`"),
        "{bad}"
    );
}

/// A solver without settings, as one of contract w1.1 or older is to the simulator: none listed, none recorded, a
/// set refused, and `end` not called.
#[test]
fn a_solver_without_settings_has_none() {
    let mut link = SolverLink::in_process(Echo { phase: Phase::Idle }).unwrap();
    assert!(link.settings().is_none(), "nothing in the slot");
    assert_eq!(link.setting_values().unwrap(), [], "nothing to record");
    let refused = link
        .set("per_cell_braking", "false")
        .unwrap_err()
        .to_string();
    assert!(refused.contains("it has no settings"), "{refused}");
    link.init(config(16)).unwrap();
    link.end().unwrap();
    assert!(!link.in_run, "the run ended without `end`");
}
