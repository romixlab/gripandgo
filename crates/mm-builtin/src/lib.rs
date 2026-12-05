//! The solvers built into `mmsim` and `mmsim-gui`: linked into the simulator and ready at once, with nothing to build.
//!
//! A built-in solver talks to the simulator through the same contract as a solver in a process of its own.
//! [`Builtin::link`] serves a fresh instance with `micromouse_sdk`'s in-process server and connects the simulator's
//! client to it ([`SolverLink::in_process`]), so every call crosses the `wire_weaver` API as it would on a socket.
//!
//! `mmsim run --algo reference_rust` runs the reference solver this way; `--algo reference_rust_kansei` runs it with
//! its fast run drifting through the corners. Building it from source and starting it as a
//! program stays possible: `mmsim run --algo examples/reference_rust`.

use mm_core::solver::{BUILTIN_DEMO_NAME, SolverError, SolverLink};

/// A solver built into the simulator.
#[derive(Debug)]
pub struct Builtin {
    /// The name `--algo` takes, for example `reference_rust`.
    pub id: &'static str,
    /// The solver's own name, as it reports it over the contract.
    pub name: &'static str,
    /// What it does, in a few words.
    pub about: &'static str,
    serve: fn() -> Result<SolverLink, SolverError>,
}

impl Builtin {
    /// A fresh instance of the solver, served in this process and connected.
    ///
    /// # Errors
    ///
    /// The runtimes do not start, or connecting fails.
    pub fn link(&self) -> Result<SolverLink, SolverError> {
        (self.serve)()
    }
}

/// The reference solver: flood-fill search, the way back and a fast run.
pub const REFERENCE: Builtin = Builtin {
    id: "reference_rust",
    name: rust_reference_solver::NAME,
    about: "flood-fill search, return and fast run; solves the maze",
    serve: || SolverLink::in_process(rust_reference_solver::Solver::new()),
};

/// The reference solver with its fast run drifting through the corners, the tyres sliding: kansei drift.
pub const REFERENCE_KANSEI: Builtin = Builtin {
    id: "reference_rust_kansei",
    name: rust_reference_solver::KANSEI_NAME,
    about: "the reference solver; its fast run drifts through the corners",
    serve: || {
        let options = rust_reference_solver::Options { kansei: true };
        SolverLink::in_process(rust_reference_solver::Solver::with(options))
    },
};

/// The demo: it cruises down corridors and turns where blocked, without a map. The simulator falls back to it when the
/// chosen solver fails.
pub const DEMO: Builtin = Builtin {
    id: "demo",
    name: BUILTIN_DEMO_NAME,
    about: "corridor cruiser, no mapping; does not solve the maze",
    serve: SolverLink::builtin_demo,
};

/// Every built-in solver, the ones that solve the maze first.
pub const ALL: [&Builtin; 3] = [&REFERENCE, &REFERENCE_KANSEI, &DEMO];

/// The built-in solver `id` names, ASCII case ignored.
pub fn find(id: &str) -> Option<&'static Builtin> {
    ALL.into_iter().find(|b| b.id.eq_ignore_ascii_case(id))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mm_core::cad::CadModel;
    use mm_core::maze::Maze;
    use mm_core::physics::RobotProfile;
    use mm_core::sim::{SimSettings, SimulationSession};

    #[test]
    fn every_builtin_serves_under_its_own_name_and_drives() {
        for builtin in ALL {
            let link = builtin.link().unwrap();
            assert_eq!(link.name(), builtin.name, "{}", builtin.id);
            let settings = SimSettings {
                max_time_s: 3.0,
                ..SimSettings::default()
            };
            let mut session = SimulationSession::new(
                Maze::generate_solvable(8, 8, 7),
                RobotProfile::default(),
                CadModel::default_classic_chassis(),
                settings,
                link,
            )
            .unwrap();
            let summary = session.run_to_completion(false).unwrap();
            assert!(
                summary.total_distance_m > 0.2,
                "{} drives the robot: {} m",
                builtin.id,
                summary.total_distance_m
            );
        }
    }

    #[test]
    fn find_takes_ids_in_any_case_and_nothing_else() {
        assert_eq!(find("reference_rust").map(|b| b.name), Some(REFERENCE.name));
        assert_eq!(find("DEMO").map(|b| b.name), Some(DEMO.name));
        assert_eq!(
            find("reference_rust_kansei").map(|b| b.name),
            Some(REFERENCE_KANSEI.name)
        );
        assert!(find("builtin").is_none(), "the demo's old id is gone");
        assert!(find("examples/reference_rust").is_none());
        assert!(find("").is_none());
        let mut ids: Vec<_> = ALL.iter().map(|b| b.id).collect();
        ids.dedup();
        assert_eq!(ids.len(), ALL.len(), "ids are unique");
    }
}
