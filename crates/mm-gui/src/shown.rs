//! The run the maze view shows, read from the app's tape: its setup, its steps, its trail and the robot at the step
//! shown.
//!
//! The run shown is the newest while the view is live, else the run whose stretch of the time axis holds the place
//! shown. Each frame the app reads on that run ([`ShownRun::sync`]): the steps flushed since, their trail points, and
//! the robot at the step its playhead is at. Nothing comes from the session itself, so the view shows any step of any
//! run as the tape holds it.

use crate::timeline::link::{Place, Steps};
use eventfull_store::Store;
use eventfull_time::Tick;
use mm_core::cad::CadModel;
use mm_core::maze::Maze;
use mm_core::render2d::TrailPoint;
use mm_core::sensor::Pose;
use mm_tape::{ReadError, RecordedRun, RobotAt, RunId};
use std::ops::RangeInclusive;
use std::sync::Arc;

/// The run shown and what was read of it.
#[derive(Default)]
pub(crate) struct ShownRun {
    run: Option<RecordedRun>,
    /// The maze the run was driven in and the robot's CAD model, read as it opened.
    setup: Option<(Maze, CadModel)>,
    /// Where the run after it starts; none for the newest run.
    next: Option<Tick>,
    /// A point a step from the run's start, every step read so far.
    trail: Vec<TrailPoint>,
    /// The robot at the step shown.
    robot: Option<RobotAt>,
    /// The run's live edge as of the steps read.
    covered: Option<Tick>,
    /// The tick of the run's first goal arrival, once there is one.
    first_goal: Option<Tick>,
}

impl ShownRun {
    /// Read run `id` of `store` on, opened anew with its setup when it is another run than before, the run after it
    /// starting at `next`, and the robot at `place`.
    ///
    /// # Errors
    ///
    /// The tape could not be read; what was read before stays.
    pub(crate) fn sync(
        &mut self,
        store: &Arc<Store>,
        (id, next): (Option<RunId>, Option<Tick>),
        place: Place,
    ) -> Result<(), ReadError> {
        let Some(id) = id else {
            *self = Self::default();
            return Ok(());
        };
        if self.id() != Some(id) {
            let run = RecordedRun::open(store, id)?;
            let setup = (run.maze()?, run.cad()?);
            *self = Self {
                run: Some(run),
                setup: Some(setup),
                ..Self::default()
            };
        }
        self.next = next;
        let Some(run) = &mut self.run else {
            return Ok(());
        };
        // the edge first: the steps read after it reach at least as far
        let covered = run.covered();
        run.read_on()?;
        let held = run.steps()?;
        let read = self.trail.len() as u64;
        if held > read {
            run.trail(read..held, &mut self.trail)?;
        }
        self.covered = covered;
        if self.first_goal.is_none() {
            self.first_goal = run.first_goal()?;
        }
        self.show(place)
    }

    /// Read the robot at `place`, unless it is the one read already.
    ///
    /// # Errors
    ///
    /// The tape could not be read.
    pub(crate) fn show(&mut self, place: Place) -> Result<(), ReadError> {
        let (Some(run), Some(steps)) = (&self.run, self.steps()) else {
            self.robot = None;
            return Ok(());
        };
        let step = steps.step(place);
        if self.robot.as_ref().is_none_or(|r| r.step != step) {
            self.robot = Some(run.robot_at(step)?);
        }
        Ok(())
    }

    /// The run's steps as read: its clock, newest step, live edge and the start of the run after it; none before its
    /// start is on the tape.
    pub(crate) fn steps(&self) -> Option<Steps> {
        let clock = self.run.as_ref()?.clock();
        let newest = (self.trail.len() as u64).checked_sub(1)?;
        Some(Steps::new(clock, newest, self.covered, self.next))
    }

    /// The id of the run shown; none before the first.
    pub(crate) fn id(&self) -> Option<RunId> {
        self.run.as_ref().map(RecordedRun::id)
    }

    /// The maze the run was driven in and the robot's CAD model, as the tape holds them.
    pub(crate) fn setup(&self) -> Option<(&Maze, &CadModel)> {
        self.setup.as_ref().map(|(maze, cad)| (maze, cad))
    }

    /// The robot at the step shown.
    pub(crate) fn robot(&self) -> Option<&RobotAt> {
        self.robot.as_ref()
    }

    /// The robot shown, for a test to turn as a run would.
    #[cfg(test)]
    pub(crate) fn robot_mut(&mut self) -> Option<&mut RobotAt> {
        self.robot.as_mut()
    }

    /// The trail of `steps`, those read of them.
    pub(crate) fn trail(&self, steps: RangeInclusive<u64>) -> &[TrailPoint] {
        let to = usize::try_from(*steps.end()).map_or(usize::MAX, |e| e.saturating_add(1));
        let to = to.min(self.trail.len());
        let from = usize::try_from(*steps.start())
            .unwrap_or(usize::MAX)
            .min(to);
        self.trail.get(from..to).unwrap_or_default()
    }

    /// The pose at step `step`, read from the tape.
    pub(crate) fn pose_at(&self, step: u64) -> Option<Pose> {
        self.run.as_ref()?.pose_at(step).ok()
    }

    /// The tick of the run's first goal arrival, once it reached one.
    pub(crate) fn first_goal(&self) -> Option<Tick> {
        self.first_goal
    }
}
