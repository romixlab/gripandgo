//! The fast run's line: the quickest way from the start to the goal over walls seen to be open, with diagonals through
//! zig-zags and turns wider than a cell where they fit.
//!
//! The planner works on a lattice of half cells. Its points are the cells' centres, the posts and the midpoints of the
//! walls between them. The line runs from one wall's midpoint to another's: a straight along a row or a column passes
//! the midpoints one cell apart, and a diagonal through a zig-zag passes them half a cell apart on either side. Each
//! piece of the line is a move from such a point in a heading, one of eight, to another:
//!
//! - a straight along a row or a column, or a diagonal, over any number of cells;
//! - a turn of 45, 90 or 135 degrees: in and out of a diagonal, round a corner in one cell or wide over two, or from
//!   one diagonal to the other;
//! - a 180-degree turn into the next row or column, or the one after.
//!
//! A turn is a clothoid, an arc and a clothoid, whose tangents meet at a corner point on the lattice. The robot's
//! yaw acceleration and grip set its speed. The planner sweeps the robot's footprint, with a margin, along every turn
//! and diagonal once. Each wall the footprint touches must be seen to be open, and each post it touches must be one
//! the maze lacks. A straight and a turn in one cell need only the walls they cross: the search drives them already.
//!
//! The search is Dijkstra's by estimated time. Its states are a point, a heading and the speed of the turn that led
//! there. A step of the search is a straight, possibly of no length, then a turn or the stop in the goal. The
//! straight is timed from the speed it starts at to the turn's own, as fast as the acceleration, the braking and the
//! cruise speed allow, and the turn by its length at its speed. A plan of a 16 by 16 maze takes some 15 ms.

use crate::drive::{BRAKING_SHARE, Driving, PIVOT_RATE_MAX, SAMPLE_M, Sample, TurnLimits};
use crate::geometry::{Geometry, wrap};
use crate::kansei::{self, Kansei};
use crate::maze::{Dir, Wall, WallMap};
use crate::units::{mps, mps2};
use micromouse_sdk::mm_api::Cell;
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::f32::consts::{FRAC_PI_4, PI, SQRT_2};

/// The share of the yaw acceleration a turn spends in each clothoid, the rest at its peak curvature: the planner
/// takes the one that is fastest for a turn's size.
const CLOTHOID_SHARES: [f32; 4] = [0.3, 0.5, 0.7, 1.0];
/// The footprint swept along a move is the robot's, this much larger on every side, in metres: room for the robot to
/// stray from its line.
const SWEEP_MARGIN_M: f32 = 0.008;
/// The longest straight the search tries, in lattice steps.
const RUN_STEPS_MAX: i32 = 64;
/// How far ahead along the line the robot looks for the sample nearest to it, in metres.
pub(crate) const NEAREST_WINDOW_M: f32 = 0.3;

/// The eight headings as lattice steps, counter-clockwise from east.
const STEPS: [(i32, i32); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

/// A heading, 0 to 7, in eighths of a turn counter-clockwise from east.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Heading(u8);

impl Heading {
    fn of(dir: Dir) -> Self {
        Self(match dir {
            Dir::East => 0,
            Dir::North => 2,
            Dir::West => 4,
            Dir::South => 6,
        })
    }

    fn step(self) -> (i32, i32) {
        STEPS.get(usize::from(self.0)).copied().unwrap_or((1, 0))
    }

    const fn is_diagonal(self) -> bool {
        self.0 % 2 == 1
    }

    /// The length of a lattice step in this heading, in half cells.
    const fn step_len(self) -> f32 {
        if self.is_diagonal() { SQRT_2 } else { 1.0 }
    }

    /// `eighths` eighths of a turn to the left of this heading, to the right where negative.
    const fn turned(self, eighths: i8) -> Self {
        Self(
            (self.0.cast_signed() + eighths)
                .rem_euclid(8)
                .cast_unsigned(),
        )
    }

    fn rad(self) -> f32 {
        f32::from(self.0) * FRAC_PI_4
    }
}

/// A point of the lattice, in half cells east and north of the maze's south-west corner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Node {
    x: i32,
    y: i32,
}

impl Node {
    fn plus(self, (dx, dy): (i32, i32), times: i32) -> Self {
        Self {
            x: self.x + dx * times,
            y: self.y + dy * times,
        }
    }

    /// Whether the line can pass this point in `heading`: at a wall's midpoint, across the wall, or at a cell's
    /// centre along a row or a column.
    fn is_anchor(self, heading: Heading) -> bool {
        let (odd_x, odd_y) = (self.x.rem_euclid(2) == 1, self.y.rem_euclid(2) == 1);
        match heading.0 {
            0 | 4 => odd_y,
            2 | 6 => odd_x,
            _ => odd_x != odd_y,
        }
    }

    fn is_wall(self) -> bool {
        (self.x + self.y).rem_euclid(2) == 1
    }

    fn metres(self, half_m: f32) -> (f32, f32) {
        (self.x as f32 * half_m, self.y as f32 * half_m)
    }

    /// The cell whose centre this point is, if it is one.
    fn cell(self) -> Option<Cell> {
        if self.x.rem_euclid(2) == 0 || self.y.rem_euclid(2) == 0 {
            return None;
        }
        Some(Cell {
            col: u8::try_from((self.x - 1) / 2).ok()?,
            row: u8::try_from((self.y - 1) / 2).ok()?,
        })
    }
}

/// What a piece of the fast run's line does, for a person reading the plan.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Kind {
    /// Straight on, along a row or a column, or diagonally, over this many half cells along the lattice.
    Straight { diagonal: bool, steps: i32 },
    /// A turn by this many degrees, left positive, whose tangents are this long from where they meet, in metres; for
    /// a 180-degree turn, how far apart its two straights are.
    Turn { degrees: i32, tangent_m: f32 },
    /// Into the goal cell's centre, to stop there.
    Stop,
}

/// The fast run as the planner made it: its pieces and the line through them.
#[derive(Debug, Clone)]
pub(crate) struct Plan {
    pub(crate) moves: Vec<Kind>,
    pub(crate) line: Vec<Sample>,
    /// The time the planner expects the run to take, in seconds.
    pub(crate) estimate_s: f32,
}

/// The speeds and limits the planner works with, in m/s, m/s² and metres.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Limits {
    pub(crate) cruise_mps: f32,
    pub(crate) accel_mps2: f32,
    pub(crate) turn: TurnLimits,
    /// How the corners drift, where they do; `None` grips through every corner.
    pub(crate) kansei: Option<Kansei>,
}

impl Limits {
    /// The limits of `driving` with the robot of `geometry`.
    pub(crate) fn of(driving: &Driving, geometry: &Geometry) -> Self {
        Self {
            cruise_mps: mps(driving.cruise),
            accel_mps2: mps2(driving.accel),
            turn: TurnLimits::of(driving.accel, geometry),
            kansei: None,
        }
    }

    /// These limits with the corners drifting as `kansei` says, where the walls leave room.
    pub(crate) fn drifting(self, kansei: Option<Kansei>) -> Self {
        Self { kansei, ..self }
    }

    /// The limits of a drifted corner, the sideways acceleration a slide's, and how it drifts; `None` where no
    /// corner drifts.
    fn sliding(self) -> Option<(Self, Kansei)> {
        let kansei = self.kansei?;
        let limits = Self {
            turn: TurnLimits {
                lateral_mps2: self.turn.lateral_mps2.min(kansei.lateral_mps2),
                ..self.turn
            },
            ..self
        };
        Some((limits, kansei))
    }
}

/// A turn's shape at a radius of 1: its clothoid share, and where it ends.
#[derive(Debug, Clone, Copy)]
struct Shape {
    theta: f32,
    clothoid_share: f32,
    end: (f32, f32),
}

impl Shape {
    fn new(theta: f32, clothoid_share: f32) -> Self {
        let mut end = (0.0, 0.0);
        let steps = 1000;
        let length = (1.0 + clothoid_share) * theta;
        let ds = length / steps as f32;
        let mut heading = 0.0f32;
        for i in 0..steps {
            let s = (i as f32 + 0.5) * ds;
            let curvature = curvature_at(s, theta, clothoid_share);
            let mid = curvature.mul_add(0.5 * ds, heading);
            end = (mid.cos().mul_add(ds, end.0), mid.sin().mul_add(ds, end.1));
            heading = curvature.mul_add(ds, heading);
        }
        Self {
            theta,
            clothoid_share,
            end,
        }
    }

    /// How far the turn starts before the point where its tangents meet, at a radius of 1.
    fn tangent(&self) -> f32 {
        let (sin, cos) = self.theta.sin_cos();
        let along = self.end.1 / sin;
        along.mul_add(-cos, self.end.0)
    }

    /// The fastest the robot drives the turn at radius `radius_m`.
    fn speed_mps(&self, radius_m: f32, limits: &Limits) -> f32 {
        let turn = &limits.turn;
        // the curvature rises to 1 / R over a clothoid of share * theta * R: the yaw rate changes at
        // v² / (share * theta * R²)
        let yaw_accel_mps = if limits.kansei.is_some() {
            // the slide turns the body, not the tyres' grip: the arc starts at once
            f32::INFINITY
        } else {
            radius_m * (turn.yaw_accel * self.clothoid_share * self.theta).sqrt()
        };
        limits
            .cruise_mps
            .min((turn.lateral_mps2 * radius_m).sqrt())
            .min(yaw_accel_mps)
            .min(turn.yaw_rate * radius_m)
    }
}

/// The curvature at `s` along a turn of `theta` at radius 1 with `share` of it in each clothoid.
fn curvature_at(s: f32, theta: f32, share: f32) -> f32 {
    let clothoid = share * theta;
    let length = (1.0 + share) * theta;
    if s < clothoid {
        s / clothoid
    } else if s > length - clothoid {
        ((length - s) / clothoid).max(0.0)
    } else {
        1.0
    }
}

/// A turn sized for the maze: its shape and radius, and its speed.
#[derive(Debug, Clone, Copy)]
struct SizedTurn {
    shape: Shape,
    radius_m: f32,
    speed_mps: f32,
    /// The robot drifts through the turn.
    drifts: bool,
}

impl SizedTurn {
    /// The fastest of `shapes` at the radius `radius_of` gives each.
    fn fastest<'s>(
        shapes: impl Iterator<Item = &'s Shape>,
        radius_of: impl Fn(&Shape) -> f32,
        limits: &Limits,
    ) -> Option<Self> {
        shapes
            .map(|&shape| {
                let radius_m = radius_of(&shape);
                Self {
                    shape,
                    radius_m,
                    speed_mps: shape.speed_mps(radius_m, limits),
                    drifts: limits.kansei.is_some(),
                }
            })
            .max_by(|a, b| a.speed_mps.total_cmp(&b.speed_mps))
    }

    fn length_m(&self) -> f32 {
        (1.0 + self.shape.clothoid_share) * self.shape.theta * self.radius_m
    }

    /// Adds the turn's samples to `line`, from `from` in `heading`, turning left when `left`.
    fn sample(&self, line: &mut Vec<Sample>, from: (f32, f32), heading: f32, left: bool) {
        let sign: f32 = if left { 1.0 } else { -1.0 };
        let length_m = self.length_m();
        let count = (length_m / SAMPLE_M).round().max(2.0) as usize;
        let ds = length_m / count as f32;
        let (mut x, mut y, mut turned) = (from.0, from.1, 0.0f32);
        let Shape {
            theta,
            clothoid_share,
            ..
        } = self.shape;
        for i in 0..count {
            let s = (i as f32 + 0.5) * ds;
            let at = s / self.radius_m;
            let curvature = curvature_at(at, theta, clothoid_share) / self.radius_m;
            let drift_rad = if self.drifts {
                sign * Kansei::drift_rad(theta, at)
            } else {
                0.0
            };
            line.push(Sample {
                x_m: x,
                y_m: y,
                heading_rad: wrap(sign.mul_add(turned, heading)),
                curvature: sign * curvature,
                speed_mps_max: self.speed_mps,
                drift_rad,
            });
            let mid = sign.mul_add(curvature.mul_add(0.5 * ds, turned), heading);
            x = mid.cos().mul_add(ds, x);
            y = mid.sin().mul_add(ds, y);
            turned = curvature.mul_add(ds, turned);
        }
    }
}

/// A move from a point of the lattice in a heading, the same from every point of its kind.
#[derive(Debug, Clone)]
struct Template {
    kind: Kind,
    /// Where the move ends, from where it starts, and the heading it ends in.
    end: (i32, i32),
    end_heading: Heading,
    /// The line, from where the move starts.
    samples: Vec<Sample>,
    /// The walls that must be seen to be open, from where the move starts.
    walls: Vec<(i32, i32)>,
    /// The posts the maze must lack, from where the move starts.
    posts: Vec<(i32, i32)>,
    /// The time the move takes, in seconds.
    time_s: f32,
    /// Its speed, in m/s; a straight's is the cruise speed.
    speed_mps: f32,
    /// Its speed as an index into [`Planner::speeds`].
    speed: usize,
    /// A drifted turn's gripping variant, for where the walls leave no room for the drift.
    grip: Option<Box<Self>>,
}

/// The robot's footprint and the maze's walls, for the sweep.
#[derive(Debug, Clone, Copy)]
struct Sweep {
    half_m: f32,
    wall_half_m: f32,
    /// Half the footprint along the robot and across it.
    along_m: f32,
    across_m: f32,
}

impl Sweep {
    fn of(geometry: &Geometry, margin_m: f32) -> Self {
        Self {
            half_m: 0.5 * geometry.cell_m,
            wall_half_m: 0.5 * geometry.wall_m,
            along_m: geometry.nose_m + margin_m,
            across_m: geometry.side_m + margin_m,
        }
    }

    /// The walls and the posts the footprint touches along `samples`, as points of the lattice.
    fn touched(&self, samples: &[Sample]) -> (Vec<Node>, Vec<Node>) {
        let (mut walls, mut posts): (Vec<Node>, Vec<Node>) = (Vec::new(), Vec::new());
        let reach_m = self.along_m.hypot(self.across_m);
        for sample in samples {
            let lo = |v: f32| ((v - reach_m) / self.half_m).floor() as i32 - 1;
            let hi = |v: f32| ((v + reach_m) / self.half_m).ceil() as i32 + 1;
            for y in lo(sample.y_m)..=hi(sample.y_m) {
                for x in lo(sample.x_m)..=hi(sample.x_m) {
                    let node = Node { x, y };
                    let is_post = x.rem_euclid(2) == 0 && y.rem_euclid(2) == 0;
                    if !is_post && !node.is_wall() {
                        continue;
                    }
                    let seen = if is_post { &mut posts } else { &mut walls };
                    if !seen.contains(&node) && self.touches(sample, node, is_post) {
                        seen.push(node);
                    }
                }
            }
        }
        (walls, posts)
    }

    /// Whether the footprint at `sample` overlaps the post or the wall at `node`.
    fn touches(&self, sample: &Sample, node: Node, is_post: bool) -> bool {
        let (cx, cy) = node.metres(self.half_m);
        // the wall runs between the posts at either end, which are checked on their own
        let long = if is_post {
            self.wall_half_m
        } else {
            self.half_m - self.wall_half_m
        };
        let (ex, ey) = if is_post || node.y.rem_euclid(2) == 0 {
            (long, self.wall_half_m)
        } else {
            (self.wall_half_m, long)
        };
        let (dx, dy) = (cx - sample.x_m, cy - sample.y_m);
        let (sin, cos) = (sample.heading_rad + sample.drift_rad).sin_cos();
        // separating axes: the box's two and the footprint's two
        let footprint_on = |ax: f32, ay: f32| {
            self.along_m * (cos * ax + sin * ay).abs()
                + self.across_m * (-sin * ax + cos * ay).abs()
        };
        let apart_x = dx.abs() > ex + footprint_on(1.0, 0.0);
        let apart_y = dy.abs() > ey + footprint_on(0.0, 1.0);
        let box_on = |ax: f32, ay: f32| ex * ax.abs() + ey * ay.abs();
        let apart_along = (dx * cos + dy * sin).abs() > self.along_m + box_on(cos, sin);
        let apart_across = (-dx * sin + dy * cos).abs() > self.across_m + box_on(-sin, cos);
        !(apart_x || apart_y || apart_along || apart_across)
    }
}

/// The moves from one kind of point: a heading and where the point lies on the lattice.
#[derive(Debug, Clone, Default)]
struct Templates {
    turns: Vec<Template>,
    /// One diagonal step, where the heading is diagonal.
    diagonal: Option<Template>,
}

/// The planner for one maze and robot: the moves from every kind of point.
struct Planner<'a> {
    map: &'a WallMap,
    limits: Limits,
    /// Every turn's shape: each angle with each clothoid share.
    shapes: Vec<Shape>,
    /// Every drifted turn's shape: nearly an arc, which the slide follows.
    drift_shapes: Vec<Shape>,
    sweep: Sweep,
    /// The footprint a drifted turn sweeps: the margin wider for the slide.
    slide_sweep: Sweep,
    /// By heading, then by whether the point's x and its y are odd.
    templates: Vec<Templates>,
    /// The speeds the moves end at: a standstill, then each turn's.
    speeds: Vec<f32>,
    width: i32,
    height: i32,
}

/// The turns the planner tries: eighths of a turn, and the tangent lengths in half cells.
const TURNS: [(i8, &[f32]); 3] = [
    (1, &[1.0, SQRT_2, 2.0 * SQRT_2]),
    (2, &[1.0, 2.0, SQRT_2, 2.0 * SQRT_2]),
    (3, &[SQRT_2, 2.0 * SQRT_2]),
];

/// The 180-degree turns: how far into the next row or column, in half cells.
const U_TURN_OFFSETS: [i32; 2] = [2, 4];

impl<'a> Planner<'a> {
    fn new(map: &'a WallMap, geometry: &'a Geometry, limits: Limits) -> Self {
        let (width, height) = map.size();
        let angles = [1.0, 2.0, 3.0, 4.0].map(|eighths| eighths * FRAC_PI_4);
        let mut planner = Self {
            map,
            limits,
            shapes: angles
                .into_iter()
                .flat_map(|theta| CLOTHOID_SHARES.map(|share| Shape::new(theta, share)))
                .collect(),
            drift_shapes: angles
                .into_iter()
                .map(|theta| Shape::new(theta, kansei::CLOTHOID_SHARE))
                .collect(),
            sweep: Sweep::of(geometry, SWEEP_MARGIN_M),
            slide_sweep: Sweep::of(geometry, kansei::SWEEP_MARGIN_M),
            templates: Vec::new(),
            speeds: vec![0.0],
            width: i32::from(width),
            height: i32::from(height),
        };
        planner.templates = (0..32u8)
            .map(|i| planner.templates_from(Heading(i / 4), (i / 2) % 2, i % 2))
            .collect();
        let speeds = &mut planner.speeds;
        let mut index = |turn: &mut Template| {
            turn.speed = if let Some(i) = speeds.iter().position(|&v| v == turn.speed_mps) {
                i
            } else {
                speeds.push(turn.speed_mps);
                speeds.len() - 1
            };
        };
        for turn in planner
            .templates
            .iter_mut()
            .flat_map(|t| t.turns.iter_mut())
        {
            index(turn);
            if let Some(grip) = turn.grip.as_deref_mut() {
                index(grip);
            }
        }
        planner
    }

    fn half_m(&self) -> f32 {
        self.sweep.half_m
    }

    /// The footprint `turn` sweeps.
    const fn sweep_of(&self, turn: &SizedTurn) -> &Sweep {
        if turn.drifts {
            &self.slide_sweep
        } else {
            &self.sweep
        }
    }

    /// The shapes of a turn by `theta`, gripping or drifted as `limits` say.
    fn shapes_of(&self, theta: f32, limits: &Limits) -> impl Iterator<Item = &Shape> {
        let shapes = if limits.kansei.is_some() {
            &self.drift_shapes
        } else {
            &self.shapes
        };
        shapes
            .iter()
            .filter(move |shape| (shape.theta - theta).abs() < 1e-3)
    }

    /// The moves in `heading` from a point whose x is odd when `odd_x` is 1, and whose y is odd when `odd_y` is.
    fn templates_from(&self, heading: Heading, odd_x: u8, odd_y: u8) -> Templates {
        let start = Node {
            x: 2 + i32::from(odd_x),
            y: 2 + i32::from(odd_y),
        };
        if !start.is_anchor(heading) {
            return Templates::default();
        }
        let mut turns = Vec::new();
        for (eighths, tangents) in TURNS {
            for &tangent in tangents {
                for side in [1, -1] {
                    turns.extend(self.turn(start, heading, eighths * side, tangent));
                }
            }
        }
        if !heading.is_diagonal() {
            for offset in U_TURN_OFFSETS {
                for left in [true, false] {
                    turns.extend(self.u_turn(start, heading, offset, left));
                }
            }
        }
        let diagonal = heading
            .is_diagonal()
            .then(|| self.diagonal_step(start, heading));
        Templates { turns, diagonal }
    }

    /// A turn by `eighths` from `start` in `heading`, whose tangents are `tangent` half cells long, if one fits the
    /// lattice.
    fn turn(&self, start: Node, heading: Heading, eighths: i8, tangent: f32) -> Option<Template> {
        let out = heading.turned(eighths);
        // the corner as near as the tangent allows, and the first point past the turn on the way out
        let (corner, end) = (0..=6).find_map(|j| {
            if (j as f32) * heading.step_len() < tangent - 1e-3 {
                return None;
            }
            let corner = start.plus(heading.step(), j);
            (1..=6)
                .filter(|&k| (k as f32) * out.step_len() >= tangent - 1e-3)
                .map(|k| corner.plus(out.step(), k))
                .find(|end| end.is_anchor(out))
                .map(|end| (corner, end))
        })?;
        let theta = f32::from(eighths.unsigned_abs()) * FRAC_PI_4;
        let half_m = self.half_m();
        let tangent_m = tangent * half_m;
        self.gripping_or_drifted(|limits| {
            let turn = SizedTurn::fastest(
                self.shapes_of(theta, limits),
                |shape| tangent_m / shape.tangent(),
                limits,
            )?;
            Some(self.turn_along(&turn, (start, corner, end), heading, (eighths, tangent)))
        })
    }

    /// The turn `turn` by `eighths` from `start` in `heading`, round `corner` and on to `end`, its tangents `tangent`
    /// half cells long.
    fn turn_along(
        &self,
        turn: &SizedTurn,
        (start, corner, end): (Node, Node, Node),
        heading: Heading,
        (eighths, tangent): (i8, f32),
    ) -> Template {
        let out = heading.turned(eighths);
        let half_m = self.half_m();
        let tangent_m = tangent * half_m;
        let (corner_m, start_m) = (corner.metres(half_m), start.metres(half_m));
        let (ix, iy) = unit(heading);
        let (ox, oy) = unit(out);
        let turn_in = (
            ix.mul_add(-tangent_m, corner_m.0),
            iy.mul_add(-tangent_m, corner_m.1),
        );
        let turn_out = (
            ox.mul_add(tangent_m, corner_m.0),
            oy.mul_add(tangent_m, corner_m.1),
        );
        let mut samples = Vec::new();
        let cruise = self.limits.cruise_mps;
        straight_samples(&mut samples, start_m, turn_in, heading.rad(), cruise);
        turn.sample(&mut samples, turn_in, heading.rad(), eighths > 0);
        straight_samples(
            &mut samples,
            turn_out,
            end.metres(half_m),
            out.rad(),
            cruise,
        );
        let in_one_cell =
            !heading.is_diagonal() && eighths.abs() == 2 && (tangent - 1.0).abs() < 1e-3;
        // a drifted turn sweeps the body turned into it, wider than the cell's walls alone
        let (walls, posts) = if in_one_cell && !turn.drifts {
            (crossed(start, corner, end), Vec::new())
        } else {
            self.sweep_of(turn).touched(&samples)
        };
        let length_m = path_length(&samples);
        self.template(
            Kind::Turn {
                degrees: i32::from(eighths) * 45,
                tangent_m,
            },
            (start, end, out),
            samples,
            (&walls, &posts),
            (length_m / turn.speed_mps, turn.speed_mps),
        )
    }

    /// A 180-degree turn from `start` in `heading` into the row or column `offset` half cells to the left, or to the
    /// right.
    fn u_turn(&self, start: Node, heading: Heading, offset: i32, left: bool) -> Option<Template> {
        let side = heading.turned(if left { 2 } else { -2 });
        let end = start.plus(side.step(), offset);
        let out = heading.turned(4);
        let half_m = self.half_m();
        let offset_m = offset as f32 * half_m;
        self.gripping_or_drifted(|limits| {
            let turn = SizedTurn::fastest(
                self.shapes_of(PI, limits),
                |shape| offset_m / shape.end.1,
                limits,
            )?;
            let mut samples = Vec::new();
            turn.sample(&mut samples, start.metres(half_m), heading.rad(), left);
            let (walls, posts) = self.sweep_of(&turn).touched(&samples);
            let length_m = path_length(&samples);
            Some(self.template(
                Kind::Turn {
                    degrees: if left { 180 } else { -180 },
                    tangent_m: offset_m,
                },
                (start, end, out),
                samples,
                (&walls, &posts),
                (length_m / turn.speed_mps, turn.speed_mps),
            ))
        })
    }

    /// The turn `build` makes with the planner's limits: gripping, or drifted where the planner drifts, with the
    /// gripping turn kept for where the walls leave no room for the drift.
    fn gripping_or_drifted(&self, build: impl Fn(&Limits) -> Option<Template>) -> Option<Template> {
        let gripping = build(&Limits {
            kansei: None,
            ..self.limits
        })?;
        let Some((sliding, kansei)) = self.limits.sliding() else {
            return Some(gripping);
        };
        match build(&sliding) {
            Some(mut drifted) if drifted.speed_mps >= kansei.speed_min_mps => {
                drifted.grip = Some(Box::new(gripping));
                Some(drifted)
            }
            _ => Some(gripping),
        }
    }

    /// One step from `start` in the diagonal `heading`.
    fn diagonal_step(&self, start: Node, heading: Heading) -> Template {
        let end = start.plus(heading.step(), 1);
        let half_m = self.half_m();
        let mut samples = Vec::new();
        let cruise = self.limits.cruise_mps;
        straight_samples(
            &mut samples,
            start.metres(half_m),
            end.metres(half_m),
            heading.rad(),
            cruise,
        );
        let (walls, posts) = self.sweep.touched(&samples);
        let time_s = path_length(&samples) / cruise;
        self.template(
            Kind::Straight {
                diagonal: true,
                steps: 1,
            },
            (start, end, heading),
            samples,
            (&walls, &posts),
            (time_s, cruise),
        )
    }

    /// A template of a move from `start` to `end` in `heading`, with all positions taken from `start`.
    fn template(
        &self,
        kind: Kind,
        (start, end, end_heading): (Node, Node, Heading),
        mut samples: Vec<Sample>,
        (walls, posts): (&[Node], &[Node]),
        (time_s, speed_mps): (f32, f32),
    ) -> Template {
        let (sx, sy) = start.metres(self.half_m());
        for sample in &mut samples {
            sample.x_m -= sx;
            sample.y_m -= sy;
        }
        Template {
            kind,
            end: (end.x - start.x, end.y - start.y),
            end_heading,
            samples,
            walls: walls
                .iter()
                .map(|w| (w.x - start.x, w.y - start.y))
                .collect(),
            posts: posts
                .iter()
                .map(|p| (p.x - start.x, p.y - start.y))
                .collect(),
            time_s,
            speed_mps,
            speed: 0,
            grip: None,
        }
    }

    fn templates_at(&self, node: Node, heading: Heading) -> Option<&Templates> {
        let odd = |v: i32| usize::from(v.rem_euclid(2) == 1);
        self.templates
            .get(usize::from(heading.0) * 4 + odd(node.x) * 2 + odd(node.y))
    }

    /// What the map knows of the wall at `node`, a wall's midpoint; closed outside the maze.
    fn wall(&self, node: Node) -> Wall {
        let cell = |x: i32, y: i32| {
            Some(Cell {
                col: u8::try_from(x).ok()?,
                row: u8::try_from(y).ok()?,
            })
        };
        let side = if node.y.rem_euclid(2) == 0 {
            // a wall along a row: the south side of the cell north of it
            cell((node.x - 1) / 2, node.y / 2).map(|c| (c, Dir::South))
        } else {
            cell(node.x / 2, (node.y - 1) / 2).map(|c| (c, Dir::West))
        };
        match side {
            Some((c, dir)) if self.map.contains(c) => self.map.wall(c, dir),
            // the north and east edges of the maze
            _ => Wall::Closed,
        }
    }

    /// Whether the move `template` from `at` passes: every wall it touches seen open, every post it touches absent.
    fn clear(&self, at: Node, template: &Template) -> bool {
        template
            .walls
            .iter()
            .all(|&w| self.wall(at.plus(w, 1)) == Wall::Open)
            && template.posts.iter().all(|&p| {
                let post = at.plus(p, 1);
                !self.map.post_stands(post.x / 2, post.y / 2)
            })
    }

    fn in_maze(&self, node: Node) -> bool {
        (0..=2 * self.width).contains(&node.x) && (0..=2 * self.height).contains(&node.y)
    }

    /// The time to drive `length_m` straight from `from_mps` to `to_mps`, as fast as the cruise speed, the
    /// acceleration and the braking allow.
    fn run_s(&self, length_m: f32, from_mps: f32, to_mps: f32) -> f32 {
        let cruise = self.limits.cruise_mps;
        let (up, down) = (
            self.limits.accel_mps2,
            BRAKING_SHARE * self.limits.accel_mps2,
        );
        let change_m = if to_mps > from_mps {
            (to_mps * to_mps - from_mps * from_mps) / (2.0 * up)
        } else {
            (from_mps * from_mps - to_mps * to_mps) / (2.0 * down)
        };
        if length_m <= change_m {
            // the robot changes speed over the turns either side too
            return length_m / f32::midpoint(from_mps, to_mps).max(0.1);
        }
        let ramps_m = (cruise * cruise - from_mps * from_mps) / (2.0 * up)
            + (cruise * cruise - to_mps * to_mps) / (2.0 * down);
        let peak = if ramps_m <= length_m {
            cruise
        } else {
            // the speed at which speeding up and braking meet
            ((length_m + from_mps * from_mps / (2.0 * up) + to_mps * to_mps / (2.0 * down))
                / (0.5 / up + 0.5 / down))
                .sqrt()
        };
        let ramps_m = (peak * peak - from_mps * from_mps) / (2.0 * up)
            + (peak * peak - to_mps * to_mps) / (2.0 * down);
        (peak - from_mps) / up + (peak - to_mps) / down + (length_m - ramps_m).max(0.0) / peak
    }
}

/// A unit vector in `heading`.
fn unit(heading: Heading) -> (f32, f32) {
    let (sin, cos) = heading.rad().sin_cos();
    (cos, sin)
}

/// Adds samples every [`SAMPLE_M`] on the line from `from` up to `to`, `to` itself left out.
fn straight_samples(
    line: &mut Vec<Sample>,
    from: (f32, f32),
    to: (f32, f32),
    heading_rad: f32,
    speed_mps_max: f32,
) {
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    let length_m = dx.hypot(dy);
    let count = (length_m / SAMPLE_M).round() as usize;
    line.extend((0..count).map(|i| {
        let share = i as f32 / count as f32;
        Sample {
            x_m: dx.mul_add(share, from.0),
            y_m: dy.mul_add(share, from.1),
            heading_rad,
            curvature: 0.0,
            speed_mps_max,
            drift_rad: 0.0,
        }
    }));
}

/// The length of the line through `samples`, a sample's spacing past the last.
fn path_length(samples: &[Sample]) -> f32 {
    let between: f32 = samples
        .windows(2)
        .map(|w| match w {
            [a, b] => (b.x_m - a.x_m).hypot(b.y_m - a.y_m),
            _ => 0.0,
        })
        .sum();
    between + SAMPLE_M
}

/// The walls' midpoints on the way from `start` past `corner` to `end`, both straight along the lattice; `start` left
/// out.
fn crossed(start: Node, corner: Node, end: Node) -> Vec<Node> {
    let mut walls = Vec::new();
    for (from, to) in [(start, corner), (corner, end)] {
        let (dx, dy) = ((to.x - from.x).signum(), (to.y - from.y).signum());
        let mut at = from;
        while at != to {
            at = at.plus((dx, dy), 1);
            if at.is_wall() && at != start {
                walls.push(at);
            }
        }
    }
    walls
}

/// A state of the search: a point, a heading, and the speed the move into it ended at, as an index into
/// [`Planner::speeds`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    node: Node,
    heading: Heading,
    speed: usize,
}

/// How the search reached a state: from which state, straight on for how many lattice steps, then by which turn;
/// into the goal when `None`.
#[derive(Debug, Clone, Copy)]
struct Came {
    from: State,
    run: i32,
    turn: Option<usize>,
    /// The turn is a drifted one's gripping variant: the drift touched a wall.
    gripped: bool,
    /// The index of the state it came from; `None` at the start.
    prev: Option<usize>,
}

impl Planner<'_> {
    fn index(&self, state: State) -> Option<usize> {
        if !self.in_maze(state.node) {
            return None;
        }
        let w = usize::try_from(2 * self.width + 1).ok()?;
        let (x, y) = (
            usize::try_from(state.node.x).ok()?,
            usize::try_from(state.node.y).ok()?,
        );
        Some(((y * w + x) * 8 + usize::from(state.heading.0)) * self.speeds.len() + state.speed)
    }

    fn state_count(&self) -> usize {
        let side = |n: i32| usize::try_from(2 * n + 1).unwrap_or(0);
        side(self.width) * side(self.height) * 8 * self.speeds.len()
    }

    /// The moves out of `state`: straight on as far as the walls seen allow, then a turn or the goal. Each with the
    /// state it leads to, `None` for the goal, and its time.
    fn moves(&self, state: State, goals: &[Cell]) -> Vec<(Option<State>, Came, f32)> {
        let mut moves = Vec::new();
        let State { node, heading, .. } = state;
        let from_mps = self.speeds.get(state.speed).copied().unwrap_or(0.0);
        let mut at = node;
        for run in 0..=RUN_STEPS_MAX {
            if run > 0 {
                if !self.step_open(at, heading) {
                    break;
                }
                at = at.plus(heading.step(), 1);
                if !self.in_maze(at) {
                    break;
                }
            }
            if !at.is_anchor(heading) || (run > 0 && at.cell().is_some()) {
                continue;
            }
            let run_m = run as f32 * heading.step_len() * self.half_m();
            let came = |turn, gripped| Came {
                from: state,
                run,
                turn,
                gripped,
                prev: None,
            };
            if Self::into_goal(at, heading, goals) {
                let stop_s = self.run_s(run_m + self.half_m(), from_mps, 0.0);
                moves.push((None, came(None, false), stop_s));
            }
            let Some(templates) = self.templates_at(at, heading) else {
                continue;
            };
            for (i, turn) in templates.turns.iter().enumerate() {
                let (turn, gripped) = if self.clear(at, turn) {
                    (turn, false)
                } else if let Some(grip) = turn.grip.as_deref()
                    && self.clear(at, grip)
                {
                    (grip, true)
                } else {
                    continue;
                };
                let next = State {
                    node: at.plus(turn.end, 1),
                    heading: turn.end_heading,
                    speed: turn.speed,
                };
                let time_s = self.run_s(run_m, from_mps, turn.speed_mps) + turn.time_s;
                moves.push((Some(next), came(Some(i), gripped), time_s));
            }
        }
        moves
    }

    /// Whether the robot can drive one lattice step from `at` in `heading`: through an open wall along a row or a
    /// column, past the posts that stand and through open walls on a diagonal.
    fn step_open(&self, at: Node, heading: Heading) -> bool {
        if heading.is_diagonal() {
            self.templates_at(at, heading)
                .and_then(|t| t.diagonal.as_ref())
                .is_some_and(|step| self.clear(at, step))
        } else {
            let next = at.plus(heading.step(), 1);
            !next.is_wall() || self.wall(next) == Wall::Open
        }
    }

    /// Whether the robot at `node` in `heading` drives straight into the centre of one of `goals`.
    fn into_goal(node: Node, heading: Heading, goals: &[Cell]) -> bool {
        !heading.is_diagonal()
            && node
                .plus(heading.step(), 1)
                .cell()
                .is_some_and(|cell| goals.contains(&cell))
    }

    /// The plan through the moves the search made to the goal, the last of them `last`.
    fn build(&self, came: &[Option<Came>], last: Came, estimate_s: f32) -> Option<Plan> {
        let mut path = vec![last];
        let mut at = last.prev;
        while let Some(i) = at {
            let step = came.get(i).copied().flatten()?;
            path.push(step);
            at = step.prev;
        }
        path.reverse();
        let half_m = self.half_m();
        let cruise = self.limits.cruise_mps;
        let (mut moves, mut line) = (Vec::new(), Vec::new());
        for Came {
            from,
            run,
            turn,
            gripped,
            ..
        } in path
        {
            let heading = from.heading;
            let at = from.node.plus(heading.step(), run);
            if run > 0 {
                let (a, b) = (from.node.metres(half_m), at.metres(half_m));
                straight_samples(&mut line, a, b, heading.rad(), cruise);
                moves.push(Kind::Straight {
                    diagonal: heading.is_diagonal(),
                    steps: run,
                });
            }
            if let Some(i) = turn {
                let turn = self.templates_at(at, heading)?.turns.get(i)?;
                let turn = if gripped { turn.grip.as_deref()? } else { turn };
                let (x, y) = at.metres(half_m);
                line.extend(turn.samples.iter().map(|s| Sample {
                    x_m: s.x_m + x,
                    y_m: s.y_m + y,
                    ..*s
                }));
                moves.push(turn.kind);
            } else {
                let centre = at.plus(heading.step(), 1);
                let (a, b) = (at.metres(half_m), centre.metres(half_m));
                straight_samples(&mut line, a, b, heading.rad(), cruise);
                line.push(Sample {
                    x_m: b.0,
                    y_m: b.1,
                    heading_rad: heading.rad(),
                    curvature: 0.0,
                    speed_mps_max: 0.0,
                    drift_rad: 0.0,
                });
                moves.push(Kind::Stop);
            }
        }
        Some(Plan {
            moves,
            line,
            estimate_s,
        })
    }
}

/// The search's bookkeeping: the best time to each state, how it was reached, and the queue.
struct Search {
    best_us: Vec<u64>,
    came: Vec<Option<Came>>,
    reached: Vec<Option<State>>,
    /// The time so far in microseconds, and the state's index.
    queue: BinaryHeap<(Reverse<u64>, usize)>,
    /// The quickest way into the goal found so far, and its time.
    goal: Option<(u64, Came)>,
}

impl Search {
    /// Queues each of `moves` from the state of index `prev`, reached after `cost_us`, where it is the quickest way
    /// yet to where it leads.
    fn relax(
        &mut self,
        planner: &Planner<'_>,
        (prev, cost_us): (Option<usize>, u64),
        moves: Vec<(Option<State>, Came, f32)>,
    ) {
        for (next, came, time_s) in moves {
            let next_us = cost_us + micros(time_s);
            let came = Came { prev, ..came };
            let Some(next) = next else {
                if self.goal.is_none_or(|(g, _)| next_us < g) {
                    self.goal = Some((next_us, came));
                }
                continue;
            };
            let Some(j) = planner.index(next) else {
                continue;
            };
            if let (Some(best), Some(slot), Some(reached)) = (
                self.best_us.get_mut(j),
                self.came.get_mut(j),
                self.reached.get_mut(j),
            ) && next_us < *best
            {
                *best = next_us;
                *slot = Some(came);
                *reached = Some(next);
                self.queue.push((Reverse(next_us), j));
            }
        }
    }
}

/// `seconds` in whole microseconds.
fn micros(seconds: f32) -> u64 {
    (seconds.max(0.0) * 1e6).round() as u64
}

/// The quickest fast run from the centre of `start`, facing `facing_rad`, to the centre of one of `goals`, over the
/// walls `map` has seen to be open; `None` when no such path is known.
pub(crate) fn fast_run(
    map: &WallMap,
    geometry: &Geometry,
    limits: Limits,
    (start, facing_rad): (Cell, f32),
    goals: &[Cell],
) -> Option<Plan> {
    let planner = Planner::new(map, geometry, limits);
    let states = planner.state_count();
    let mut search = Search {
        best_us: vec![u64::MAX; states],
        came: vec![None; states],
        reached: vec![None; states],
        queue: BinaryHeap::new(),
        goal: None,
    };
    let origin = Node {
        x: 2 * i32::from(start.col) + 1,
        y: 2 * i32::from(start.row) + 1,
    };
    for dir in Dir::ALL {
        let state = State {
            node: origin,
            heading: Heading::of(dir),
            speed: 0,
        };
        // the robot turns on the spot to face its first move
        let pivot_s = wrap(dir.heading_rad() - facing_rad).abs() / PIVOT_RATE_MAX;
        let moves = planner.moves(state, goals);
        search.relax(&planner, (None, micros(pivot_s)), moves);
    }
    while let Some((Reverse(cost_us), i)) = search.queue.pop() {
        if search.goal.is_some_and(|(g, _)| g <= cost_us) {
            break;
        }
        if search.best_us.get(i).is_some_and(|&b| cost_us > b) {
            continue;
        }
        let Some(state) = search.reached.get(i).copied().flatten() else {
            continue;
        };
        let moves = planner.moves(state, goals);
        search.relax(&planner, (Some(i), cost_us), moves);
    }
    let (total_us, last) = search.goal?;
    planner.build(&search.came, last, total_us as f32 * 1e-6)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drive::FAST;
    use micromouse_sdk::mm_api::post_index;

    const fn cell(col: u8, row: u8) -> Cell {
        Cell { col, row }
    }

    /// A `width` by `height` map, every wall seen, open only between the neighbours along `path`.
    fn corridor(width: u8, height: u8, path: &[Cell]) -> WallMap {
        let mut map = WallMap::new(width, height);
        for col in 0..width {
            for row in 0..height {
                for dir in Dir::ALL {
                    map.set(cell(col, row), dir, Wall::Closed);
                }
            }
        }
        for pair in path.windows(2) {
            if let [a, b] = *pair {
                map.set(a, Dir::between(a, b).expect("neighbours"), Wall::Open);
            }
        }
        map
    }

    fn plan(map: &WallMap, start: Cell, goal: Cell) -> Plan {
        plan_drifting(map, (start, goal), None)
    }

    /// The fast run's plan from `start` to `goal`, its corners drifting as `kansei` says.
    fn plan_drifting(map: &WallMap, (start, goal): (Cell, Cell), kansei: Option<Kansei>) -> Plan {
        let geometry = Geometry::CLASSIC;
        let limits = Limits::of(&FAST.within_grip(&geometry), &geometry).drifting(kansei);
        let facing = Dir::North.heading_rad();
        fast_run(map, &geometry, limits, (start, facing), &[goal]).expect("a path is known")
    }

    /// An 8 by 8 map with an open room of two by two cells, (3, 3) to (4, 4), round the post at (4, 4). The way runs
    /// east along row 3 from the start at (0, 3) into the room, and back west along row 4 to the goal at (0, 4). The
    /// maze lacks the posts `absent`, each a column and a row.
    fn room(absent: &[(u8, u8)]) -> WallMap {
        let path = [
            cell(0, 3),
            cell(1, 3),
            cell(2, 3),
            cell(3, 3),
            cell(4, 3),
            cell(4, 4),
            cell(3, 4),
            cell(2, 4),
            cell(1, 4),
            cell(0, 4),
        ];
        let mut map = corridor(8, 8, &path);
        map.set(cell(3, 3), Dir::North, Wall::Open);
        let flags: Vec<bool> = (0..9 * 9)
            .map(|i| {
                absent
                    .iter()
                    .any(|&(col, row)| post_index(8, col, row) == i)
            })
            .collect();
        map.without_posts(&flags).expect("a flag for each post")
    }

    /// Whether the robot's footprint, swept along the plan's line, touches the room's centre post.
    fn touches_the_centre_post(plan: &Plan) -> bool {
        let (_, posts) = Sweep::of(&Geometry::CLASSIC, SWEEP_MARGIN_M).touched(&plan.line);
        posts.contains(&Node { x: 8, y: 8 })
    }

    #[test]
    fn a_room_without_its_centre_post_lets_a_faster_line_through() {
        let open = plan(&room(&[(4, 4)]), cell(0, 3), cell(0, 4));
        let posted = plan(&room(&[]), cell(0, 3), cell(0, 4));
        assert!(
            open.estimate_s < posted.estimate_s,
            "{} s without the post, {} s with it: {:?}, {:?}",
            open.estimate_s,
            posted.estimate_s,
            open.moves,
            posted.moves
        );
        assert!(
            touches_the_centre_post(&open),
            "the faster line turns where the post would stand: {:?}",
            open.moves
        );
    }

    #[test]
    fn a_post_that_stands_keeps_the_line_off_it() {
        let posted = plan(&room(&[]), cell(0, 3), cell(0, 4));
        assert!(
            !touches_the_centre_post(&posted),
            "the line touches the post: {:?}",
            posted.moves
        );
        let elsewhere = plan(&room(&[(6, 6)]), cell(0, 3), cell(0, 4));
        assert!(
            (elsewhere.estimate_s - posted.estimate_s).abs() < 1e-6,
            "a post absent off the way changes nothing"
        );
    }

    #[test]
    fn a_zig_zag_becomes_one_diagonal() {
        let path = [
            cell(0, 0),
            cell(0, 1),
            cell(0, 2),
            cell(1, 2),
            cell(1, 3),
            cell(2, 3),
            cell(2, 4),
            cell(3, 4),
            cell(3, 5),
            cell(4, 5),
            cell(4, 6),
            cell(4, 7),
        ];
        let plan = plan(&corridor(8, 8, &path), cell(0, 0), cell(4, 7));
        let diagonals: Vec<_> = plan
            .moves
            .iter()
            .filter(|m| matches!(m, Kind::Straight { diagonal: true, .. }))
            .collect();
        assert!(
            matches!(diagonals.as_slice(), [Kind::Straight { steps, .. }] if *steps >= 5),
            "{:?}",
            plan.moves
        );
        let quarter_turns = plan
            .moves
            .iter()
            .filter(|m| {
                matches!(
                    m,
                    Kind::Turn {
                        degrees: 90 | -90,
                        ..
                    }
                )
            })
            .count();
        assert_eq!(quarter_turns, 0, "{:?}", plan.moves);
    }

    /// Up five cells from (0, 0), and right four cells to (4, 4): one corner, to the right.
    const L: [Cell; 9] = [
        cell(0, 0),
        cell(0, 1),
        cell(0, 2),
        cell(0, 3),
        cell(0, 4),
        cell(1, 4),
        cell(2, 4),
        cell(3, 4),
        cell(4, 4),
    ];

    #[test]
    fn only_a_drifting_plan_turns_the_body_from_its_line() {
        let map = corridor(6, 6, &L);
        let gripping = plan(&map, cell(0, 0), cell(4, 4));
        assert!(
            gripping.line.iter().all(|s| s.drift_rad == 0.0),
            "a gripping plan has no drift"
        );
        let kansei = Kansei::of(&Geometry::CLASSIC).expect("the classic mouse's motors are known");
        let drifted = plan_drifting(&map, (cell(0, 0), cell(4, 4)), Some(kansei));
        let most = drifted
            .line
            .iter()
            .map(|s| s.drift_rad)
            .fold(0.0f32, f32::min);
        assert!(
            (-0.36..-0.3).contains(&most),
            "the right turn drifts right by 20 degrees: {most}"
        );
        assert!(
            drifted.line.iter().all(|s| s.drift_rad <= 0.0),
            "and never to the left"
        );
        let (first, last) = (drifted.line.first(), drifted.line.last());
        assert!(
            first
                .zip(last)
                .is_some_and(|(a, b)| a.drift_rad == 0.0 && b.drift_rad == 0.0),
            "the straights grip"
        );
    }

    #[test]
    fn an_l_becomes_a_two_cell_turn() {
        let plan = plan(&corridor(6, 6, &L), cell(0, 0), cell(4, 4));
        let turns: Vec<_> = plan
            .moves
            .iter()
            .filter(|m| matches!(m, Kind::Turn { .. }))
            .collect();
        assert!(
            matches!(turns.as_slice(), [Kind::Turn { degrees: -90, tangent_m }] if (*tangent_m - 0.18).abs() < 1e-4),
            "{:?}",
            plan.moves
        );
    }
}
