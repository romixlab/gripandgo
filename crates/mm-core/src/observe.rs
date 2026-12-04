//! What a simulation session reports as it runs: each solver tick and each physics step, for a recorder.
//!
//! [`SimulationSession::advance_observed`](crate::sim::SimulationSession::advance_observed) and
//! [`run_observed`](crate::sim::SimulationSession::run_observed) call a [`SessionObserver`] at every tick and step, in
//! the order they happen. The session's clock is its count of physics steps: step `n` ends at `n` physics periods
//! after the start, and a solver tick comes before the step it starts.

use crate::physics::PhysicsState;
use mm_api::{Phase, ReplyOwned, SensorFrame};

/// One solver tick: the sensors as the solver got them and its answer.
#[derive(Debug, Clone, Copy)]
pub struct SolverTick<'a> {
    /// Solver ticks before this one: 0 for the first.
    pub tick: u64,
    /// Physics steps taken before the tick: it comes at the end of step `step`, at the start for 0.
    pub step: u64,
    /// The sensors, as the solver got them.
    pub frame: &'a SensorFrame,
    /// The solver's command and status line.
    pub reply: &'a ReplyOwned,
    /// What the solver does after the tick, as it says.
    pub phase: Phase,
}

/// One physics step the session took.
#[derive(Debug, Clone, Copy)]
pub struct PhysicsStep<'a> {
    /// Physics steps taken since the start, this one included: 1 for the first.
    pub step: u64,
    /// The robot after the step.
    pub state: &'a PhysicsState,
    /// The cell the robot is in after the step: column from the west, row from the south.
    pub cell: (u32, u32),
    /// The robot came near a goal cell's centre for the first time in the run at this step.
    pub goal_reached: bool,
}

/// Takes what a session reports as it runs.
pub trait SessionObserver {
    /// A solver tick, after the solver answered.
    fn solver_tick(&mut self, tick: &SolverTick<'_>);

    /// A physics step, after it was taken.
    fn physics_step(&mut self, step: &PhysicsStep<'_>);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cad::CadModel;
    use crate::maze::Maze;
    use crate::physics::RobotProfile;
    use crate::sim::{SimSettings, SimulationSession};
    use crate::solver::SolverLink;

    /// What a run reported, in order.
    #[derive(Default)]
    struct Log {
        ticks: Vec<(u64, u64, u32, Phase)>,
        steps: u64,
        goals: Vec<u64>,
    }

    impl SessionObserver for Log {
        fn solver_tick(&mut self, tick: &SolverTick<'_>) {
            self.ticks
                .push((tick.tick, tick.step, tick.frame.tick, tick.phase));
        }

        fn physics_step(&mut self, step: &PhysicsStep<'_>) {
            self.steps += 1;
            assert_eq!(step.step, self.steps, "steps come in order, from 1");
            if step.goal_reached {
                self.goals.push(step.step);
            }
        }
    }

    #[test]
    fn an_observer_sees_every_tick_and_step_of_a_run() {
        let settings = SimSettings {
            max_time_s: 60.0,
            ..SimSettings::default()
        };
        let mut sim = SimulationSession::new(
            Maze::generate_solvable(8, 8, 7),
            RobotProfile::default(),
            CadModel::default_classic_chassis(),
            settings,
            SolverLink::builtin_demo().unwrap(),
        )
        .unwrap();
        let mut log = Log::default();
        let summary = sim.run_observed(false, &mut log).unwrap();
        assert_eq!(log.steps, sim.physics_steps());
        assert_eq!(log.ticks.len() as u64, summary.sensor_ticks);
        for (i, &(tick, step, frame_tick, _)) in log.ticks.iter().enumerate() {
            assert_eq!(tick, i as u64);
            assert_eq!(step, tick * 20, "a tick every 20 steps");
            assert_eq!(u64::from(frame_tick), tick);
        }
        assert_eq!(log.ticks.first().map(|t| t.3), Some(Phase::Exploring));
        assert_eq!(log.goals.len(), usize::from(summary.goal_reached));
    }
}
