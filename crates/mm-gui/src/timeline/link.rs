//! Time between the timeline and the trail: ticks of the `sim` clock, nanoseconds from the run's start, and the
//! app's recorded frames.

use eventfull_time::{Tick, TickSpan};
use mm_core::sim::{FrameSnapshot, SimSettings};
use std::ops::Range;

/// Ticks of the `sim` clock per second.
const TICKS_PER_S: u128 = 1_000_000_000;

/// The `sim` clock of a run's frames: each frame is the end of a physics step, its tick that step's as the tape has it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FrameClock {
    /// Physics steps a second.
    physics_hz: u64,
}

impl FrameClock {
    /// The clock of a run with `settings`.
    pub(crate) fn of(settings: &SimSettings) -> Self {
        // the rate is clamped to 200 Hz and up; the tape refuses a rate that is not whole
        let physics_hz = settings.physics_rate_hz().round() as u64;
        Self { physics_hz }
    }

    /// The tick of the physics step `time_s` seconds from the run's start, as the tape writes it.
    pub(crate) fn tick_of(self, time_s: f32) -> Tick {
        let step = (f64::from(time_s) * self.physics_hz as f64)
            .round()
            .max(0.0) as u128;
        let ns = step * TICKS_PER_S / u128::from(self.physics_hz);
        // i64::MAX ns is 292 years of simulated time
        Tick(i64::try_from(ns).unwrap_or(i64::MAX))
    }

    /// The frame shown at tick `t`: the last one at or before it, the first for a tick before every frame; none
    /// without frames.
    pub(crate) fn frame_at(self, frames: &[FrameSnapshot], t: Tick) -> Option<usize> {
        let after = frames.partition_point(|f| self.tick_of(f.time_s) <= t);
        (!frames.is_empty()).then(|| after.saturating_sub(1))
    }

    /// The app's scrub position for a cursor put at tick `t`: the frame there, none (live) at the newest frame.
    pub(crate) fn scrub_frame_at(self, frames: &[FrameSnapshot], t: Tick) -> Option<usize> {
        let last = frames.len().checked_sub(1)?;
        self.frame_at(frames, t).filter(|&i| i < last)
    }

    /// The frames whose times `span` holds: from the first at or after its start to the last at or before its end.
    pub(crate) fn frames_in(self, frames: &[FrameSnapshot], span: TickSpan) -> Range<usize> {
        let from = frames.partition_point(|f| self.tick_of(f.time_s) < span.start());
        let to = frames.partition_point(|f| self.tick_of(f.time_s) <= span.end());
        from..to.max(from)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mm_core::cad::CadModel;
    use mm_core::maze::Maze;
    use mm_core::physics::RobotProfile;
    use mm_core::sim::{SimSettings, SimulationSession};
    use mm_core::solver::SolverLink;

    /// Frames at `times_s`, each a copy of a demo run's first frame.
    fn frames(times_s: &[f32]) -> Vec<FrameSnapshot> {
        let mut session = SimulationSession::new(
            Maze::generate_solvable(4, 4, 1),
            RobotProfile::default(),
            CadModel::default_classic_chassis(),
            SimSettings::default(),
            SolverLink::builtin_demo().unwrap(),
        )
        .unwrap();
        session.advance_by(0.1).unwrap();
        let first = session
            .frames
            .first()
            .expect("a run records frames")
            .clone();
        times_s
            .iter()
            .map(|&time_s| FrameSnapshot {
                time_s,
                ..first.clone()
            })
            .collect()
    }

    fn ms(ms: i64) -> Tick {
        Tick(ms * 1_000_000)
    }

    /// The clock at 1 kHz physics.
    fn clock() -> FrameClock {
        FrameClock { physics_hz: 1000 }
    }

    #[test]
    fn a_frame_time_is_the_tick_of_its_physics_step() {
        let c = clock();
        assert_eq!(c.tick_of(0.0), Tick(0));
        assert_eq!(c.tick_of(0.5), ms(500));
        assert_eq!(c.tick_of(140.0), Tick(140_000_000_000));
        // f32 seconds summed step by step drift off the step: 3000 steps of 1 ms
        let summed = (0..3000).fold(0.0_f32, |t, _| t + 0.001);
        assert_ne!(f64::from(summed), 3.0, "the sum drifts");
        assert_eq!(c.tick_of(summed), ms(3000), "the tick is the step's");
        let odd = FrameClock { physics_hz: 600 };
        assert_eq!(odd.tick_of(0.005), Tick(5_000_000), "step 3 at 600 Hz");
        assert_eq!(
            odd.tick_of(1.0 / 600.0),
            Tick(1_666_666),
            "floored, as the tape writes it"
        );
    }

    #[test]
    fn the_frame_at_a_tick_is_the_last_one_at_or_before_it() {
        let f = frames(&[0.0, 0.25, 0.5, 0.75]);
        assert_eq!(clock().frame_at(&f, ms(0)), Some(0));
        assert_eq!(clock().frame_at(&f, ms(249)), Some(0));
        assert_eq!(clock().frame_at(&f, ms(250)), Some(1));
        assert_eq!(clock().frame_at(&f, ms(700)), Some(2));
        assert_eq!(
            clock().frame_at(&f, ms(9_000)),
            Some(3),
            "past the end: the newest"
        );
        assert_eq!(
            clock().frame_at(&f, Tick(-5)),
            Some(0),
            "before the start: the first"
        );
        assert_eq!(clock().frame_at(&[], ms(100)), None);
    }

    #[test]
    fn a_cursor_on_the_newest_frame_goes_back_to_live() {
        let f = frames(&[0.0, 0.25, 0.5]);
        assert_eq!(clock().scrub_frame_at(&f, ms(260)), Some(1));
        assert_eq!(
            clock().scrub_frame_at(&f, ms(500)),
            None,
            "the newest frame is live"
        );
        assert_eq!(clock().scrub_frame_at(&f, ms(4_000)), None);
        assert_eq!(clock().scrub_frame_at(&[], ms(10)), None);
    }

    #[test]
    fn a_selection_holds_the_frames_inside_it() {
        let f = frames(&[0.0, 0.25, 0.5, 0.75, 1.0]);
        let span = |a, b| TickSpan::new(ms(a), ms(b)).unwrap();
        assert_eq!(
            clock().frames_in(&f, span(250, 750)),
            1..4,
            "both ends are frames"
        );
        assert_eq!(clock().frames_in(&f, span(100, 600)), 1..3);
        assert_eq!(clock().frames_in(&f, span(300, 400)), 2..2, "none inside");
        assert_eq!(clock().frames_in(&f, span(900, 5_000)), 4..5);
        assert_eq!(clock().frames_in(&f, TickSpan::instant(ms(500))), 2..3);
    }
}
