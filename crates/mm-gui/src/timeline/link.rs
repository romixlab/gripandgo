//! Time between the timeline and the maze view: ticks of the `sim` clock, nanoseconds from the run's start, and the
//! physics steps of the run on the tape.

use eventfull_time::Tick;
use mm_tape::StepClock;

/// Where the maze view is in the run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Place {
    /// At the run's newest step, following it while the run plays.
    Live,
    /// At the tick the person put the cursor at, or a replay reached: the step there is shown.
    At(Tick),
}

/// A run's steps as the tape holds them: its clock and its newest step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Steps {
    pub(crate) clock: StepClock,
    /// The newest step the tape holds.
    pub(crate) newest: u64,
}

impl Steps {
    /// The step shown at `place`: the newest one live, else the last at or before its tick, at most the newest.
    pub(crate) fn step(self, place: Place) -> u64 {
        match place {
            Place::Live => self.newest,
            Place::At(t) => self.clock.step_at(t).min(self.newest),
        }
    }

    /// The tick of the timeline's cursor at `place`: the newest step's live, else the place's own.
    pub(crate) fn tick(self, place: Place) -> Tick {
        match place {
            Place::Live => self.clock.tick_of(self.newest),
            Place::At(t) => t,
        }
    }

    /// The place `seconds` of the run after `place`, replayed: live once at or past the newest step's tick.
    pub(crate) fn played(self, place: Place, seconds: f64) -> Place {
        let Place::At(t) = place else {
            return Place::Live;
        };
        // a replay moves a few seconds a frame at most: far inside i64's nanoseconds
        let to = Tick(t.0.saturating_add((seconds * 1e9).round() as i64));
        if to >= self.clock.tick_of(self.newest) {
            Place::Live
        } else {
            Place::At(to)
        }
    }

    /// The place of step `step` along the tape; none past the newest step, which the run has to take first.
    pub(crate) fn place_of(self, step: u64) -> Option<Place> {
        (step <= self.newest).then(|| Place::At(self.clock.tick_of(step)))
    }

    /// The place of step `step`, as the scrubber sets it: live at the newest.
    pub(crate) fn scrubbed(self, step: u64) -> Place {
        if step >= self.newest {
            Place::Live
        } else {
            Place::At(self.clock.tick_of(step))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(ms: i64) -> Tick {
        Tick(ms * 1_000_000)
    }

    /// A run at 1 kHz physics whose newest step is 3000, 3 s from its start.
    fn steps() -> Steps {
        Steps {
            clock: StepClock::new(1000).expect("1 kHz"),
            newest: 3000,
        }
    }

    #[test]
    fn a_cursor_shows_the_step_at_or_before_it_and_stays_where_it_was_put() {
        let s = steps();
        let put = Tick(1_234_567_891);
        assert_eq!(s.step(Place::At(put)), 1234);
        assert_eq!(s.tick(Place::At(put)), put, "the cursor stays at its tick");
        assert_eq!(s.step(Place::At(ms(1235))), 1235, "a step a millisecond");
        assert_eq!(s.step(Place::At(ms(0))), 0);
        assert_eq!(
            s.step(Place::At(Tick(-5))),
            0,
            "before the start: the start"
        );
        assert_eq!(
            s.step(Place::At(ms(9_000))),
            3000,
            "past the end: the newest"
        );
        assert_eq!(s.tick(Place::At(ms(9_000))), ms(9_000));
    }

    #[test]
    fn live_is_the_newest_step_and_its_tick() {
        let s = steps();
        assert_eq!(s.step(Place::Live), 3000);
        assert_eq!(s.tick(Place::Live), ms(3000), "the newest step's tick");
        let odd = Steps {
            clock: StepClock::new(600).expect("600 Hz"),
            newest: 1,
        };
        assert_eq!(
            odd.tick(Place::Live),
            Tick(1_666_666),
            "floored, as the tape writes it"
        );
    }

    #[test]
    fn a_step_or_a_scrub_moves_one_physics_step() {
        let s = steps();
        let stepped = |place| s.place_of(s.step(place) + 1);
        let put = Place::At(Tick(1_234_567_891));
        assert_eq!(stepped(put), Some(Place::At(ms(1235))));
        assert_eq!(stepped(Place::At(ms(2999))), Some(Place::At(ms(3000))));
        assert_eq!(stepped(Place::At(ms(3000))), None, "the run takes it");
        assert_eq!(stepped(Place::Live), None);
        assert_eq!(s.scrubbed(1500), Place::At(ms(1500)));
        assert_eq!(s.scrubbed(1501), Place::At(ms(1501)), "a step apart");
        assert_eq!(s.scrubbed(3000), Place::Live, "the newest is live");
    }

    #[test]
    fn a_replay_goes_live_at_the_newest_step() {
        let s = steps();
        assert_eq!(s.played(Place::At(ms(1000)), 0.25), Place::At(ms(1250)));
        assert_eq!(s.played(Place::At(ms(2900)), 0.1), Place::Live);
        assert_eq!(s.played(Place::Live, 0.1), Place::Live);
    }
}
