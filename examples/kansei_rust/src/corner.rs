//! Where and how fast the fast run drifts: each corner of the planned line, redrawn as an arc a slide can hold.
//!
//! A corner is a stretch of the line that curves one way. The reference solver draws it as a clothoid, its curvature
//! rising from none to a peak halfway and falling back, which gripping tyres can follow. A slide cannot: its tyres
//! push with their kinetic grip from the moment they break, and the robot turns at a radius its speed sets. So each
//! drifted corner becomes a straight, an arc and a straight between the same two ends, driven at the speed at which
//! the kinetic grip holds the robot on the arc.
//!
//! The drift, the body turned into the turn, rises at the arc's start, holds through its middle and falls back to
//! none over its last part, the counter-yaw. The body so turned, its footprint a margin larger than a gripping
//! corner's, must clear every wall and post along the corner. A corner takes the largest drift and then the widest
//! arc that clear; where none does, or where the arc is too slow for the tyres to break, the robot grips through the
//! reference solver's corner.

use crate::stage::FLICK_SPEED_SHARE;
use micromouse_sdk::mm_api::Acceleration;
use rust_reference_solver::units::acceleration;
use rust_reference_solver::{Clearance, Geometry, SAMPLE_M, Sample, YAW_RATE_MAX, wrap};
use std::f32::consts::PI;
use std::ops::Range;

/// How far the body may turn from the line through the middle of a drifted corner, in radians, largest first: 20
/// down to 10 degrees. Larger drifts slide the robot off its line before it catches it.
const DRIFT_CHOICES_RAD: [f32; 3] = [0.35, 0.26, 0.17];
/// An arc's radius, as shares of the widest that fits between the corner's ends, widest first.
const RADIUS_SHARES: [f32; 4] = [1.0, 0.85, 0.7, 0.55];
/// The drift rises over this share of an arc's length...
const RISE_SHARE: f32 = 0.1;
/// ...falls back to none over this share...
const RELEASE_SHARE: f32 = 0.4;
/// ...and is gone this share before the arc's end: the tyres slide on for a while, and grip round the rest.
const GRIP_SHARE: f32 = 0.3;
/// The footprint a drifted corner sweeps is the robot's, turned by the drift, this much larger on every side, in
/// metres: a slide strays farther from its line than a rolling tyre does.
const SWEEP_MARGIN_M: f32 = 0.008;
/// The robot speeds up from standstill at this share of its tyres' grip at most, for where a corner can drift.
const RUN_UP_SHARE: f32 = 0.5;
/// The body turns toward the angle it holds from the line at the slide's yaw acceleration times this, in rad/s per
/// radian off: the turn rate a slide gives the body in about a tick. A body the slide turns slowly is asked more; a
/// larger gain overshoots and spins the robot.
const GAIN_S: f32 = 0.024;
/// Through a drift's rise, the slide slows the body's turn from the line at this share of its yaw acceleration: the
/// rest of the tyres' kinetic grip holds the robot on its arc.
const RISE_YAW_SHARE: f32 = 0.3;
/// A corner turns at most this far, in radians, to be redrawn: past it, its two straights hardly meet.
const TURN_MAX_RAD: f32 = 0.75 * PI;

/// How the fast run drifts through its corners, for one robot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Drift {
    /// The slowest a corner drifts at, in m/s: the fastest turn breaks the tyres' grip from there on.
    pub(crate) speed_min_mps: f32,
    /// The most acceleration the tyres give while they slide, in m/s².
    slide_mps2: f32,
    /// How fast the robot speeds up from standstill at most, in m/s².
    run_up_mps2: f32,
    /// The command's acceleration through a drift: each wheel's rim may speed up as fast as the motors' yaw
    /// acceleration asks.
    pub(crate) accel: Acceleration,
    /// How fast the body turns toward the angle it holds from the line, in rad/s per radian off.
    pub(crate) gain: f32,
    /// The most yaw acceleration the tyres give while they slide, in rad/s².
    pub(crate) slide_yaw_accel: f32,
    /// How fast a slide slows the body's turn from the line through a drift's rise, in rad/s².
    pub(crate) rise_yaw_accel: f32,
}

/// A drifted corner: its samples and the drift at each.
struct Redrawn {
    samples: Vec<Sample>,
    drift_rad: Vec<f32>,
}

impl Drift {
    /// Drifting with the robot of `geometry`, or `None` where the contract does not say the motors' or the slide's
    /// yaw acceleration, or a command cannot carry the rim acceleration it asks.
    pub(crate) fn of(geometry: &Geometry) -> Option<Self> {
        let accel = acceleration(0.5 * geometry.motor_yaw_accel? * geometry.track_m).ok()?;
        let slide_yaw_accel = geometry.slide_yaw_accel?;
        Some(Self {
            speed_min_mps: geometry.grip_mps2 / YAW_RATE_MAX,
            slide_mps2: geometry.slide_mps2,
            run_up_mps2: RUN_UP_SHARE * geometry.grip_mps2,
            accel,
            gain: GAIN_S * slide_yaw_accel,
            slide_yaw_accel,
            rise_yaw_accel: RISE_YAW_SHARE * slide_yaw_accel,
        })
    }

    /// Redraws each corner of `line` that a slide can drive and that clears the walls, and gives the drift at each
    /// sample of the new line, left positive, in radians.
    pub(crate) fn plan(&self, line: &mut Vec<Sample>, clearance: &Clearance<'_>) -> Vec<f32> {
        let mut drawn = Vec::with_capacity(line.len());
        let mut body = Vec::with_capacity(line.len());
        let mut from = 0;
        for corner in corners(line) {
            let Some(redrawn) = self.redraw(line, corner.clone(), clearance) else {
                continue;
            };
            drawn.extend_from_slice(line.get(from..corner.start).unwrap_or_default());
            body.resize(drawn.len(), 0.0);
            drawn.extend(redrawn.samples);
            body.extend(redrawn.drift_rad);
            from = corner.end;
        }
        drawn.extend_from_slice(line.get(from..).unwrap_or_default());
        body.resize(drawn.len(), 0.0);
        *line = drawn;
        body
    }

    /// The corner `corner` of `line` redrawn for a drift, or `None` where no drift clears the walls or the arc is too
    /// slow.
    fn redraw(
        &self,
        line: &[Sample],
        corner: Range<usize>,
        clearance: &Clearance<'_>,
    ) -> Option<Redrawn> {
        let (first, last) = (line.get(corner.start)?, line.get(corner.end)?);
        let turn_rad = wrap(last.heading_rad - first.heading_rad);
        if turn_rad.abs() > TURN_MAX_RAD || turn_rad.abs() < 0.1 {
            return None;
        }
        let ends = Ends::of(first, last, turn_rad)?;
        DRIFT_CHOICES_RAD.iter().find_map(|&most_rad| {
            RADIUS_SHARES.iter().find_map(|&share| {
                let radius_m = share * ends.radius_max_m;
                let speed_mps = (self.slide_mps2 * radius_m).sqrt();
                // the speed the robot can reach from the start of the run, where it stood
                let reach_mps = (2.0 * self.run_up_mps2 * corner.start as f32 * SAMPLE_M).sqrt();
                if speed_mps < self.speed_min_mps || reach_mps < speed_mps / FLICK_SPEED_SHARE {
                    return None;
                }
                let (samples, arc) = ends.draw(radius_m, speed_mps);
                let drift_rad: Vec<f32> = (0..samples.len())
                    .map(|i| most_rad.copysign(turn_rad) * profile(i, &arc))
                    .collect();
                let poses = samples
                    .iter()
                    .zip(&drift_rad)
                    .map(|(s, rad)| (s.x_m, s.y_m, s.heading_rad + rad));
                clearance
                    .clears(poses, SWEEP_MARGIN_M)
                    .then_some(Redrawn { samples, drift_rad })
            })
        })
    }
}

/// A corner's two ends, and where its two straights meet.
struct Ends {
    first: Sample,
    turn_rad: f32,
    /// From the first end to where the straights meet, in metres.
    in_m: f32,
    /// From where the straights meet to the last end, in metres.
    out_m: f32,
    /// The widest arc that fits between the ends, in metres.
    radius_max_m: f32,
}

impl Ends {
    /// The corner from `first` to `last`, turning `turn_rad` left, or `None` where its straights meet behind an end.
    fn of(first: &Sample, last: &Sample, turn_rad: f32) -> Option<Self> {
        let (s0, c0) = first.heading_rad.sin_cos();
        let (s1, c1) = last.heading_rad.sin_cos();
        let (dx, dy) = (last.x_m - first.x_m, last.y_m - first.y_m);
        // first + in * u0 = last - out * u1
        let det = c0.mul_add(s1, -s0 * c1);
        let in_m = dx.mul_add(s1, -dy * c1) / det;
        let out_m = c0.mul_add(dy, -s0 * dx) / det;
        if in_m <= 0.0 || out_m <= 0.0 {
            return None;
        }
        Some(Self {
            first: *first,
            turn_rad,
            in_m,
            out_m,
            radius_max_m: in_m.min(out_m) / (0.5 * turn_rad.abs()).tan(),
        })
    }

    /// The corner as a straight, an arc of `radius_m` and a straight, every sample at most `speed_mps`, and the
    /// range of the arc's samples.
    fn draw(&self, radius_m: f32, speed_mps: f32) -> (Vec<Sample>, Range<usize>) {
        let tangent_m = radius_m * (0.5 * self.turn_rad.abs()).tan();
        let arc_m = radius_m * self.turn_rad.abs();
        let lead_m = self.in_m - tangent_m;
        let length_m = lead_m + arc_m + (self.out_m - tangent_m);
        let count = (length_m / SAMPLE_M).round().max(1.0) as usize;
        let step_m = length_m / count as f32;
        let way = self.turn_rad.signum();
        let curvature = radius_m.recip().copysign(self.turn_rad);
        let (x0_m, y0_m, h0_rad) = (self.first.x_m, self.first.y_m, self.first.heading_rad);
        let (s0, c0) = h0_rad.sin_cos();
        // where the arc starts and ends
        let (xa_m, ya_m) = (lead_m.mul_add(c0, x0_m), lead_m.mul_add(s0, y0_m));
        let h1_rad = h0_rad + self.turn_rad;
        let (s1, c1) = h1_rad.sin_cos();
        let (xb_m, yb_m) = (
            (way * radius_m).mul_add(s1 - s0, xa_m),
            (way * radius_m).mul_add(c0 - c1, ya_m),
        );
        let mut samples = Vec::with_capacity(count);
        let mut arc = count..count;
        for i in 0..count {
            let along_m = i as f32 * step_m;
            let (x_m, y_m, heading_rad, on_arc) = if along_m < lead_m {
                (
                    along_m.mul_add(c0, x0_m),
                    along_m.mul_add(s0, y0_m),
                    h0_rad,
                    false,
                )
            } else if along_m < lead_m + arc_m {
                let heading_rad = (way * (along_m - lead_m) / radius_m) + h0_rad;
                let (sh, ch) = heading_rad.sin_cos();
                let x_m = (way * radius_m).mul_add(sh - s0, xa_m);
                let y_m = (way * radius_m).mul_add(c0 - ch, ya_m);
                (x_m, y_m, heading_rad, true)
            } else {
                let past_m = along_m - lead_m - arc_m;
                (
                    past_m.mul_add(c1, xb_m),
                    past_m.mul_add(s1, yb_m),
                    h1_rad,
                    false,
                )
            };
            if on_arc && arc.start == count {
                arc.start = i;
            }
            if !on_arc && arc.start < count && arc.end == count {
                arc.end = i;
            }
            samples.push(Sample {
                x_m,
                y_m,
                heading_rad: wrap(heading_rad),
                curvature: if on_arc { curvature } else { 0.0 },
                speed_mps_max: speed_mps,
            });
        }
        (samples, arc)
    }
}

/// The corners of `line`: each stretch of samples that curves one way, as a range of indices.
fn corners(line: &[Sample]) -> Vec<Range<usize>> {
    let mut corners = Vec::new();
    let mut start: Option<usize> = None;
    for (i, s) in line.iter().enumerate() {
        let same_way = start
            .and_then(|a| line.get(a))
            .is_some_and(|a| a.curvature.signum() == s.curvature.signum());
        match start {
            Some(a) if s.curvature == 0.0 || !same_way => {
                corners.push(a..i);
                start = (s.curvature != 0.0).then_some(i);
            }
            None if s.curvature != 0.0 => start = Some(i),
            _ => {}
        }
    }
    if let Some(a) = start {
        corners.push(a..line.len());
    }
    corners
}

/// The drift at sample `i` of a corner whose arc is `arc`, as a share of the corner's largest.
fn profile(i: usize, arc: &Range<usize>) -> f32 {
    let count = arc.len().max(1) as f32;
    let at = (i as f32 - arc.start as f32 + 0.5) / count;
    let rising = at / RISE_SHARE;
    let falling = (1.0 - GRIP_SHARE - at) / RELEASE_SHARE;
    rising.min(falling).clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::FRAC_PI_2;

    fn sample(curvature: f32) -> Sample {
        Sample {
            x_m: 0.0,
            y_m: 0.0,
            heading_rad: 0.0,
            curvature,
            speed_mps_max: 1.0,
        }
    }

    #[test]
    fn a_corner_is_a_stretch_that_curves_one_way() {
        let line: Vec<Sample> = [0.0, 1.0, 2.0, 1.0, -1.0, -2.0, 0.0, 0.0, 3.0]
            .map(sample)
            .to_vec();
        assert_eq!(corners(&line), vec![1..4, 4..6, 8..9]);
    }

    #[test]
    fn a_drift_rises_at_the_arcs_start_holds_and_is_gone_at_its_end() {
        let arc = 20..220;
        assert!(profile(10, &arc) == 0.0, "none before the arc");
        assert!(profile(20, &arc) < 0.1, "little at its start");
        assert!(
            (profile(60, &arc) - 1.0).abs() < 1e-6,
            "held a fifth of the way"
        );
        assert!(profile(160, &arc) < 0.02, "none toward its end");
    }

    #[test]
    fn a_quarter_turn_redrawn_ends_where_the_corner_ends() {
        let last = Sample {
            x_m: 0.1,
            y_m: 0.1,
            heading_rad: FRAC_PI_2,
            ..sample(0.0)
        };
        let ends = Ends::of(&sample(0.0), &last, FRAC_PI_2).expect("the straights meet ahead");
        assert!(
            (ends.radius_max_m - 0.1).abs() < 1e-5,
            "{}",
            ends.radius_max_m
        );
        let (samples, arc) = ends.draw(0.07, 0.8);
        let [.., before, end] = samples.as_slice() else {
            panic!("a corner has samples")
        };
        let step_m = (end.x_m - before.x_m).hypot(end.y_m - before.y_m);
        let x_m = step_m.mul_add(end.heading_rad.cos(), end.x_m);
        let y_m = step_m.mul_add(end.heading_rad.sin(), end.y_m);
        assert!((x_m - 0.1).abs() < 1e-4, "{x_m}");
        assert!((y_m - 0.1).abs() < 1e-4, "{y_m}");
        assert!(
            (end.heading_rad - FRAC_PI_2).abs() < 0.01,
            "{}",
            end.heading_rad
        );
        let arc_m = arc.len() as f32 * SAMPLE_M;
        assert!((arc_m - 0.07 * FRAC_PI_2).abs() < 2.0 * SAMPLE_M, "{arc_m}");
    }

    #[test]
    fn without_the_motors_yaw_bound_no_corner_drifts() {
        let unsaid = Geometry {
            motor_yaw_accel: None,
            ..Geometry::CLASSIC
        };
        assert_eq!(Drift::of(&unsaid), None);
    }
}
