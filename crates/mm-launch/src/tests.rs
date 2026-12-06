use super::*;
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::observe::{PhysicsStep, SessionObserver, SolverTick};
use mm_core::physics::RobotProfile;
use mm_core::sim::{SimSettings, SimulationSession};
use mm_solver_host::CSolver;
use std::sync::{Arc, Mutex};

/// Whether a status line the solver sent contains a text.
struct StatusSeen {
    text: &'static str,
    seen: bool,
}

impl SessionObserver for StatusSeen {
    fn solver_tick(&mut self, tick: &SolverTick<'_>) {
        self.seen |= tick.reply.status.contains(self.text);
    }

    fn physics_step(&mut self, _step: &PhysicsStep<'_>) {}
}

fn repo() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// Serves the library `built` through the solver host on a local socket, on threads of this test, until the
/// returned sender drops.
fn host_in_thread(
    built: &Built,
    socket: &Path,
) -> (tokio::sync::oneshot::Sender<()>, tokio::runtime::Runtime) {
    let Built::Library(library) = built else {
        panic!("expected a library, got {built:?}");
    };
    let solver: micromouse_sdk::SharedSolver =
        Arc::new(Mutex::new(CSolver::load(library).unwrap()));
    let runtime = tokio::runtime::Builder::new_multi_thread()
        .worker_threads(1)
        .enable_all()
        .build()
        .unwrap();
    let (stop, stopped) = tokio::sync::oneshot::channel::<()>();
    let socket = socket.to_path_buf();
    runtime.spawn(async move {
        micromouse_sdk::serve_local_socket(solver, &socket, async {
            stopped.await.ok();
        })
        .await
        .unwrap();
    });
    (stop, runtime)
}

#[test]
fn c_and_cpp_templates_run_through_the_solver_host() {
    let sdk = repo().join("sdk");
    // each template's settings with their defaults, and one the test sets
    for (source, name, defaults, set) in [
        (
            "examples/c_template/template.c",
            "C11 SDK Starter Template",
            &[
                ("cruise_speed", "0.7 m/s"),
                ("front_free", "0.085 m"),
                ("centering", "true"),
            ][..],
            ("centering", "false"),
        ),
        (
            "examples/cpp_template/template.cpp",
            "C++20 SDK Starter Template",
            &[("cruise_speed", "0.75 m/s"), ("steer_gain_deg_per_m", "70")][..],
            ("cruise_speed", "0.9 m/s"),
        ),
    ] {
        let built = build(&repo().join(source), &sdk).unwrap();
        let socket = ww_local_socket::runtime_dir().unwrap().join(format!(
            "mm-launch-test-{}-{}.sock",
            std::process::id(),
            name.len()
        ));
        let served = host_in_thread(&built, &socket);
        let started = std::time::Instant::now();
        while !socket.exists() {
            assert!(started.elapsed().as_secs() < 5, "the host did not serve");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }

        let mut solver = SolverLink::local_socket(&socket).unwrap();
        assert_eq!(solver.name(), name);
        let listed: Vec<_> = solver
            .settings()
            .unwrap()
            .all()
            .iter()
            .map(|s| (s.name.as_str(), s.default.as_str()))
            .collect();
        assert_eq!(listed, defaults, "{name}");
        solver.set(set.0, set.1).unwrap();
        let settings = SimSettings {
            max_time_s: 4.0,
            ..SimSettings::default()
        };
        let mut session = SimulationSession::new(
            Maze::generate_solvable(8, 8, 7),
            RobotProfile::default(),
            CadModel::default_classic_chassis(),
            settings,
            solver,
        )
        .unwrap();
        let mut template = StatusSeen {
            text: "Template",
            seen: false,
        };
        let summary = session.run_observed(false, &mut template).unwrap();
        assert!(
            summary.sensor_ticks >= 190,
            "{name}: {} ticks",
            summary.sensor_ticks
        );
        assert!(
            summary.total_distance_m > 0.2,
            "{name} should drive the robot"
        );
        assert!(template.seen, "{name} names itself in its status");
        let ran = summary
            .solver_settings
            .iter()
            .find(|s| s.name == set.0)
            .unwrap();
        assert_eq!(ran.value, set.1, "{name} records the value it ran with");
        assert_eq!(
            summary.solver_settings.len(),
            defaults.len(),
            "{name} records every setting"
        );
        drop(session);
        drop(served);
    }
}

#[test]
fn a_missing_solver_is_a_build_error() {
    assert!(matches!(
        build(Path::new("/nonexistent/solver.c"), &repo().join("sdk")),
        Err(BuildError::NotFound(_))
    ));
    assert!(matches!(
        build(&repo().join("README.md"), &repo().join("sdk")),
        Err(BuildError::Unsupported(_))
    ));
}
