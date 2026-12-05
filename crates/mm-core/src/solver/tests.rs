use super::*;
use mm_api::{Cell, Command, Imu, Odometry, Phase, Ranges, Robot, Speed, Walls};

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
