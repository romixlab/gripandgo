//! What the robot does at a tick of the fast run: grip, flick, or hold a drift.
//!
//! While the tyres slide, they push with their kinetic grip in the direction the robot asks of them. The robot keeps
//! its line with its speed: it speeds up where it would come inside the line, which tilts the push forward and widens
//! its turn, and slows a little where it would come outside. It gives the drifts up and catches the line when a slide
//! carries it too far off or turns into a spin, and grips through the rest of the corner.
//!
//! Where the tyres break before the flick has turned the body, the body would turn into the drift only as slowly as
//! the hold asks. The robot then rises: it asks for the fastest turn from the line that the slide can still stop at
//! the drift, slowing it at a share of the slide's yaw acceleration, until the body turns that fast.

use crate::corner::Drift;
use rust_reference_solver::Motion;

/// The flick turns the body this fast, in rad/s, until the tyres slide.
pub(crate) const FLICK_RATE: f32 = 25.0;
/// The flick starts where the drift ahead begins this share of the way to where the robot's turn takes effect.
pub(crate) const FLICK_AHEAD_SHARE: f32 = 0.5;
/// The robot flicks only at this share of the arc's speed or more: slower, the slide turns it inside the arc.
pub(crate) const FLICK_SPEED_SHARE: f32 = 0.9;
/// The robot flicks only this close to its line or closer, in metres: the corner's arc clears the walls by little
/// more.
const FLICK_OFF_MAX_M: f32 = 0.008;
/// The robot gives the drifts up when the flick turns the body this far past the line, in radians, before the tyres
/// slide...
const LEAD_MAX_RAD: f32 = 0.4;
/// ...or when a slide carries the robot this far off the line, in metres.
const OFF_LINE_MAX_M: f32 = 0.025;
/// ...or when the body turns this far from where the robot moves, in radians: past it, the slide turns into a spin.
const SLIP_MAX_RAD: f32 = 0.6;
/// While it holds a drift, the robot asks for this much more speed than it has, in m/s, to make up for the slide's
/// drag...
const HOLD_SPEED_UP_MPS: f32 = 0.1;
/// ...and this much more, in m/s per metre, the farther inside its line it will be...
const LINE_GAIN: f32 = 40.0;
/// ...this long ahead, in seconds...
const LOOK_AHEAD_S: f32 = 0.08;
/// ...but never more than this much below the speed it has, in m/s: braking hard in a slide spins the robot...
const SPEED_DOWN_MAX_MPS: f32 = 0.05;
/// ...or this much above.
const SPEED_UP_MAX_MPS: f32 = 0.8;

/// Whether the robot drifts through the corner it is in.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) enum Drifting {
    /// The robot drifts through the corners planned for it.
    #[default]
    On,
    /// The robot flicked into the corner's drift; the body may have yet to turn fast enough to reach it.
    Rising,
    /// The body turns into the corner's drift: the flick or the rise turned it.
    Turned,
    /// The robot gave the corner's drift up, and catches the line and grips through the rest of the corner.
    GaveUp,
}

/// The fast run at one tick, as the driver sees it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Corner {
    /// The drift planned at the robot's place on the line, left positive, in radians.
    pub(crate) here_rad: f32,
    /// The drift planned where the body gets to when it turns now, the drift the robot holds.
    pub(crate) target_rad: f32,
    /// The drift planned a little ahead, where the flick starts.
    pub(crate) ahead_rad: f32,
    /// How far the body turns left of the line's heading, in radians.
    pub(crate) body_left_rad: f32,
    /// How fast the body turns left of the line's heading, in rad/s.
    pub(crate) body_rate: f32,
    /// How far the robot's course turns left of the line's heading, in radians.
    pub(crate) course_left_rad: f32,
    /// How far the robot is left of the line, in metres.
    pub(crate) off_left_m: f32,
    /// The line's speed where the flick starts, in m/s: the speed at which a slide holds the robot on the arc.
    pub(crate) arc_mps: f32,
}

/// What the robot does at a tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Stage {
    /// Follow the line, the tyres gripping.
    Grip,
    /// Turn the body at `rate`, rad/s left, until the tyres slide.
    Flick { rate: f32 },
    /// Turn the body from the line at `rate`, rad/s left, on top of the line's own turn, while the tyres slide.
    Rise { rate: f32 },
    /// Hold the body turned `drift_rad` left of the line, at `speed_mps`.
    Hold { drift_rad: f32, speed_mps: f32 },
    /// Turn the body back along the line, slowing toward the line's speed, until the tyres grip.
    Catch,
}

/// What the robot does at a tick of `tick_s` at `corner`, moving as `motion` says at `speed_mps`, drifting as
/// `drift` says; `drifting` holds how far the robot got with the corner it is in.
pub(crate) fn stage(
    corner: &Corner,
    (motion, speed_mps): (&Motion, f32),
    drift: &Drift,
    tick_s: f32,
    drifting: &mut Drifting,
) -> Stage {
    let Corner {
        here_rad,
        target_rad,
        ahead_rad,
        body_left_rad,
        course_left_rad,
        off_left_m,
        arc_mps,
        ..
    } = *corner;
    let sliding = motion.slipping;
    // a drift ahead starts with a flick from grip: a slide that outlasts the drift before is caught first
    let planned_rad = if here_rad == 0.0 && !sliding {
        ahead_rad
    } else {
        here_rad
    };
    if planned_rad == 0.0 || *drifting == Drifting::GaveUp {
        if planned_rad == 0.0 && !sliding {
            *drifting = Drifting::On;
        }
        return if sliding { Stage::Catch } else { Stage::Grip };
    }
    let sign = planned_rad.signum();
    let flicked_too_far = !sliding && sign * body_left_rad > LEAD_MAX_RAD;
    let slid_off = sliding && off_left_m.abs() > OFF_LINE_MAX_M;
    let spinning = sliding && (body_left_rad - course_left_rad).abs() > SLIP_MAX_RAD;
    if flicked_too_far || slid_off || spinning {
        *drifting = Drifting::GaveUp;
        return Stage::Catch;
    }
    if !sliding {
        let rising = ahead_rad.abs() > here_rad.abs();
        let fast_enough = speed_mps.abs() >= FLICK_SPEED_SHARE * arc_mps;
        let on_line = off_left_m.abs() <= FLICK_OFF_MAX_M;
        return if rising && fast_enough && on_line {
            *drifting = Drifting::Rising;
            Stage::Flick {
                rate: sign * FLICK_RATE,
            }
        } else {
            Stage::Grip
        };
    }
    if *drifting == Drifting::Rising {
        if let Some(rate) = rise(corner, drift, tick_s) {
            return Stage::Rise { rate };
        }
        *drifting = Drifting::Turned;
    }
    let speed_mps = speed_mps.abs();
    let inside_m = sign * (speed_mps * LOOK_AHEAD_S).mul_add(course_left_rad, off_left_m);
    Stage::Hold {
        drift_rad: if target_rad == 0.0 {
            planned_rad
        } else {
            target_rad
        },
        speed_mps: LINE_GAIN
            .mul_add(inside_m, speed_mps + HOLD_SPEED_UP_MPS)
            .clamp(speed_mps - SPEED_DOWN_MAX_MPS, speed_mps + SPEED_UP_MAX_MPS),
    }
}

/// The rate, rad/s left of the line's turn, at which the body rises into the drift at `corner`, or `None` where the
/// flick turned it, it turns away from the drift or it turns fast enough already.
fn rise(corner: &Corner, drift: &Drift, tick_s: f32) -> Option<f32> {
    let planned_rad = corner.ahead_rad.abs().max(corner.target_rad.abs());
    let sign = corner.ahead_rad.signum();
    let (turned_rad, rate) = (sign * corner.body_left_rad, sign * corner.body_rate);
    // in a tick, the slide alone turns the body by its yaw acceleration * tick² / 2: the flick turned it if it
    // turned half that
    let flicked = turned_rad >= 0.25 * drift.slide_yaw_accel * tick_s * tick_s;
    let to_go_rad = planned_rad - turned_rad;
    if flicked || rate < 0.0 || to_go_rad <= 0.0 {
        return None;
    }
    // the body turns at the rate asked for a tick, then slows: rate * tick + rate² / (2 * accel) = to go
    let accel = drift.rise_yaw_accel;
    let stoppable = accel * (tick_s.mul_add(tick_s, 2.0 * to_go_rad / accel).sqrt() - tick_s);
    (rate < stoppable).then_some(sign * stoppable)
}

#[cfg(test)]
mod tests {
    use super::*;
    use micromouse_sdk::mm_api::Speed;
    use rust_reference_solver::Geometry;

    /// A tick of the simulator's solver, in seconds.
    const TICK_S: f32 = 0.02;

    #[test]
    fn the_robot_flicks_holds_and_after_a_slide_off_the_line_grips_to_the_corners_end() {
        let motion = |slipping| Motion {
            forward: Speed::bounded(800_000),
            lateral_mps: 0.2,
            slipping,
        };
        let entry = Corner {
            here_rad: 0.0,
            target_rad: 0.0,
            ahead_rad: -0.3,
            body_left_rad: 0.0,
            body_rate: 0.0,
            course_left_rad: 0.0,
            off_left_m: 0.0,
            arc_mps: 0.8,
        };
        let drift = Drift::of(&Geometry::CLASSIC).expect("the classic mouse drifts");
        let mut drifting = Drifting::On;
        assert_eq!(
            stage(&entry, (&motion(false), 0.8), &drift, TICK_S, &mut drifting),
            Stage::Flick { rate: -FLICK_RATE },
            "a right turn flicks right"
        );
        let unturned = Corner {
            here_rad: -0.35,
            target_rad: -0.35,
            ahead_rad: -0.35,
            ..entry
        };
        let Stage::Rise { rate } = stage(
            &unturned,
            (&motion(true), 0.8),
            &drift,
            TICK_S,
            &mut drifting,
        ) else {
            panic!("tyres that broke before the flick turned the body rise into the drift")
        };
        assert!(rate < 0.0, "a right turn rises right: {rate}");
        let held = Corner {
            body_left_rad: -0.05,
            ..unturned
        };
        let on_line = Stage::Hold {
            drift_rad: -0.35,
            speed_mps: 0.8 + HOLD_SPEED_UP_MPS,
        };
        assert_eq!(
            stage(&held, (&motion(true), 0.8), &drift, TICK_S, &mut drifting),
            on_line,
            "on the line, the robot holds the planned drift and speeds up a little"
        );
        let inside = Corner {
            off_left_m: -0.01,
            ..held
        };
        let Stage::Hold { speed_mps, .. } =
            stage(&inside, (&motion(true), 0.8), &drift, TICK_S, &mut drifting)
        else {
            panic!("the robot holds the drift")
        };
        assert!(
            speed_mps > 0.8 + HOLD_SPEED_UP_MPS,
            "inside a right turn, the robot speeds up more: {speed_mps}"
        );
        let off = Corner {
            off_left_m: -0.03,
            ..held
        };
        let catch = Stage::Catch;
        assert_eq!(
            stage(&off, (&motion(true), 0.8), &drift, TICK_S, &mut drifting),
            catch,
            "a slide off the line gives up"
        );
        assert_eq!(
            stage(&held, (&motion(true), 0.8), &drift, TICK_S, &mut drifting),
            catch,
            "and straightens through the rest of the corner"
        );
        let after = Corner {
            here_rad: 0.0,
            target_rad: 0.0,
            ahead_rad: 0.0,
            ..held
        };
        assert_eq!(
            stage(&after, (&motion(false), 0.8), &drift, TICK_S, &mut drifting),
            Stage::Grip
        );
        assert_eq!(
            drifting,
            Drifting::On,
            "past the corner, the robot drifts again"
        );
        assert_eq!(
            stage(&entry, (&motion(false), 0.8), &drift, TICK_S, &mut drifting),
            Stage::Flick { rate: -FLICK_RATE },
            "through the next corner"
        );
        assert_eq!(
            stage(&entry, (&motion(true), 0.8), &drift, TICK_S, &mut drifting),
            Stage::Catch,
            "a slide that outlasts the drift before is caught before the next"
        );
    }
}
