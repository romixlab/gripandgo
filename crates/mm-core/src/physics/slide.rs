//! The tyres while the robot slides: each wheel's contact patch on its own.
//!
//! A wheel touches the floor at its contact patch, on the axle, half the track from the centre of mass. The patch
//! moves over the floor at the body's speed there, less the speed its rim turns at: that difference is the patch's
//! slip. A patch sticks while its static grip holds it, and slides once the slip outgrows it. A sliding patch pulls
//! against its slip with its kinetic grip, whatever the slip's size: Coulomb friction along the slip. Each wheel
//! carries half the robot's weight. Rolling resistance and the centre of mass's offset play no part in a slide.
//!
//! The motors turn the rims. While the rims grip, the body and the rims move as one and the motors push the body.
//! While they slide, a motor that pushes harder than the patch pulls back spins its rim up: the slip then has a part
//! along the wheel, and the friction turns forward. A robot that spins its rims at the speed of its motion over the
//! cosine of its slip angle feels the friction square to its motion: it slides round at a steady speed.
//!
//! The friction near zero slip is regularised: below [`SLIP_CORE`] it grows in proportion to the slip. It fades to
//! nothing as the slip does and never flips from one side to the other between two steps. Each step solves the
//! friction at the slip the step ends with, implicitly, so even a rim that weighs little next to the friction it
//! feels settles without ringing.

use super::{VELOCITY_SERVO_TAU_S, YAW_SERVO_TAU_S, share_wheels, wheel_force_bounds};

/// The slip speed, in m/s, at which a sticking patch pulls with its full static grip; below it the friction grows
/// in proportion to the slip.
///
/// A foam or silicone tyre creeps before it breaks: its tread stretches by a few percent of the speed at its peak
/// grip, about 0.02 m/s at a run's 1 m/s. The proportional core makes the friction a smooth function of the slip. A
/// patch near zero slip is neither pushed past it by a whole kinetic force in one step nor chatters about it.
const SLIP_CORE: f32 = 0.02;

/// A wheel and its motor's rotor, as a mass at the rim, in kg: what a motor's force at the rim spins up.
///
/// A micromouse wheel of about 2 g and 12 mm radius weighs about 1 g at its rim. The rotor, about 1e-8 kg·m²
/// through a 5:1 gear, adds about 2 g.
const RIM_MASS_KG: f32 = 0.003;

/// The most the yaw servo sets the rims apart per rad/s the body turns slower than asked, in m.
///
/// Rims that both spin far ahead of the floor pull along the wheels with their whole kinetic grip, however far apart
/// they turn: the patches then hardly turn the body. The cap keeps the servo from spinning the rims apart without
/// end there. At 1 m per rad/s, a turn 1 rad/s short sets the rims 1 m/s apart.
const YAW_GAIN_M_MAX: f32 = 1.0;

/// How many times a step solves the friction: each pass takes its coefficients from the slip the pass before ended
/// with.
///
/// Coulomb friction pulls with the same force whatever the slip's size. The coefficient that makes the force of the
/// step's end slip is the grip over that slip, which the step solves for. The first pass takes the slip the step
/// starts with. Each further pass shrinks the error by the share of the slip that a step's pull takes away: a
/// hundredth at a slip of 0.5 m/s, a tenth at 0.06 m/s.
const FRICTION_PASSES: usize = 3;

/// What a sliding step needs besides the body and the rims, in SI units.
#[derive(Debug, Clone, Copy)]
pub(super) struct Tyres {
    pub(super) mass: f32,
    pub(super) yaw_inertia: f32,
    pub(super) half_track: f32,
    /// Each wheel's share of the normal force.
    pub(super) wheel_load: f32,
    pub(super) mu_static: f32,
    pub(super) mu_kinetic: f32,
    /// The most force a wheel's motor gives.
    pub(super) wheel_force_max: f32,
    pub(super) dt: f32,
}

/// What the motors are asked for: the forward speed and yaw rate, the most a rim may speed up or slow down, and the
/// fastest a motor turns its rim.
#[derive(Debug, Clone, Copy)]
pub(super) struct Servo {
    pub(super) speed: f32,
    pub(super) yaw_rate: f32,
    pub(super) rim_accel_max: f32,
    pub(super) rim_speed_max: f32,
}

/// The motion one step solves for: the body's forward and lateral speed and yaw rate, and each rim's speed, left
/// then right.
#[derive(Debug, Clone, Copy)]
pub(super) struct Motion {
    pub(super) vx: f32,
    pub(super) vy: f32,
    pub(super) omega: f32,
    pub(super) rims: [f32; 2],
}

impl Motion {
    /// Each patch's slip, left then right: the body's speed at the wheel less the rim's, along the wheel and across
    /// it. The left wheel sits at +y.
    fn slips(&self, half_track: f32) -> [(f32, f32); 2] {
        let turn = half_track * self.omega;
        let [left, right] = self.rims;
        [
            (self.vx - turn - left, self.vy),
            (self.vx + turn - right, self.vy),
        ]
    }
}

/// The motion a sliding step ends with, and the force the floor gave the body over it.
#[derive(Debug, Clone, Copy)]
pub(super) struct Slid {
    pub(super) motion: Motion,
    /// Along the body and across it, both patches together.
    pub(super) force: (f32, f32),
}

/// `f` of the left wheel's `a` and `b`, then of the right wheel's.
fn pair<A, B, C>(a: [A; 2], b: [B; 2], f: impl Fn(A, B) -> C) -> [C; 2] {
    let [a_left, a_right] = a;
    let [b_left, b_right] = b;
    [f(a_left, b_left), f(a_right, b_right)]
}

#[expect(
    clippy::imprecise_flops,
    reason = "hypot calls the platform's maths library, which rounds differently on each; the square root of a \
              sum is rounded the same everywhere"
)]
fn magnitude(slip: (f32, f32)) -> f32 {
    (slip.0 * slip.0 + slip.1 * slip.1).sqrt()
}

/// Whether a patch that `slid` at the step before slides at a slip of `slip_mps`.
///
/// A sliding patch sticks again at the slip where its static law pulls as hard as its kinetic one, so the force does
/// not jump as it does.
fn slides(tyres: &Tyres, slip_mps: f32, slid: bool) -> bool {
    if slid {
        slip_mps >= SLIP_CORE * tyres.mu_kinetic / tyres.mu_static
    } else {
        slip_mps > SLIP_CORE
    }
}

/// The coefficient of a patch's friction at `slip`: the force is `-coefficient * slip`.
fn coefficient(tyres: &Tyres, slip: (f32, f32), sliding: bool) -> f32 {
    let mu = if sliding {
        tyres.mu_kinetic
    } else {
        tyres.mu_static
    };
    mu * tyres.wheel_load / magnitude(slip).max(SLIP_CORE)
}

/// One wheel in a step: its rim's speed at the start, its patch's friction coefficient, the rim acceleration its
/// servo asks for, and the least and most force its motor gives.
#[derive(Debug, Clone, Copy)]
struct Wheel {
    rim: f32,
    coefficient: f32,
    accel: f32,
    force: (f32, f32),
}

/// How a rim's speed at the step's end follows the body's speed at its wheel: `offset + share * speed`.
#[derive(Debug, Clone, Copy)]
struct Rim {
    offset: f32,
    share: f32,
    /// Whether the motor pushes with its most force, the rim turning as the push and the patch's pull leave it.
    pushed: bool,
}

impl Rim {
    /// The rim of `wheel` held to the acceleration its servo asks for.
    fn held(tyres: &Tyres, wheel: Wheel) -> Self {
        Self {
            offset: wheel.accel.mul_add(tyres.dt, wheel.rim),
            share: 0.0,
            pushed: false,
        }
    }

    /// The rim of `wheel` that its motor pushes with `force` while the patch pulls.
    fn pushed(tyres: &Tyres, wheel: Wheel, force: f32) -> Self {
        let weight = tyres.dt.mul_add(wheel.coefficient, RIM_MASS_KG);
        Self {
            offset: RIM_MASS_KG.mul_add(wheel.rim, tyres.dt * force) / weight,
            share: tyres.dt * wheel.coefficient / weight,
            pushed: true,
        }
    }

    /// The rim's speed with the body at `speed` at its wheel.
    fn at(self, speed: f32) -> f32 {
        self.share.mul_add(speed, self.offset)
    }
}

/// How far apart the rims' speeds are set per rad/s the body turns slower than asked, in m: the gyroscope's share
/// of the turn.
///
/// A patch's pull along its wheel follows its rim with a stiffness of `coefficient * (slip across / slip)^2`. A patch
/// that slides along its wheel pulls with its whole grip whatever its rim does; one that slides across it pulls in
/// proportion to its rim. With the rims `d` apart beyond what the body's turn rolls, the pulls make a couple of
/// `d * half_track * (stiffness_left + stiffness_right) / 2`. The gain sets that couple so the yaw rate closes on its
/// target in the yaw servo's time, at most [`YAW_GAIN_M_MAX`].
fn yaw_gain_m(tyres: &Tyres, coefficients: [f32; 2], slips: [(f32, f32); 2]) -> f32 {
    let [left, right] = pair(coefficients, slips, |coefficient, (along, across)| {
        let squared = along.mul_add(along, across * across);
        if squared > SLIP_CORE * SLIP_CORE {
            coefficient * across * across / squared
        } else {
            coefficient
        }
    });
    let h = tyres.half_track;
    let needed =
        2.0 * tyres.yaw_inertia / (YAW_SERVO_TAU_S * h * (left + right).max(f32::MIN_POSITIVE));
    (needed - 2.0 * h).clamp(0.0, YAW_GAIN_M_MAX)
}

/// The rim accelerations, left then right, the servos ask for from `start`, the gyroscope's share of the turn
/// `yaw_gain_m`.
fn rim_accel(tyres: &Tyres, start: &Motion, servo: &Servo, yaw_gain_m: f32) -> [f32; 2] {
    let [left, right] = start.rims;
    let half_apart = 0.5
        * yaw_gain_m.mul_add(
            servo.yaw_rate - start.omega,
            2.0 * tyres.half_track * servo.yaw_rate,
        );
    let cap = (-servo.rim_accel_max, servo.rim_accel_max);
    let (common, turn) = share_wheels(
        (servo.speed - f32::midpoint(left, right)) / VELOCITY_SERVO_TAU_S,
        (half_apart - 0.5 * (right - left)) / VELOCITY_SERVO_TAU_S,
        cap,
        cap,
    );
    let max = servo.rim_speed_max;
    pair(start.rims, [common - turn, common + turn], |rim, accel| {
        accel.clamp(
            ((-max - rim) / tyres.dt).min(0.0),
            ((max - rim) / tyres.dt).max(0.0),
        )
    })
}

/// The motion after one step of `tyres` from `start`, each rim as `rims` says: implicit in the friction, explicit in
/// the turning frame's terms.
fn solve(tyres: &Tyres, start: &Motion, wheels: [Wheel; 2], rims: [Rim; 2]) -> Motion {
    let Tyres {
        mass,
        yaw_inertia,
        half_track: h,
        dt,
        ..
    } = *tyres;
    // the force along the body at a patch is `pull - stiffness * speed of the body there`
    let [(stiff_left, pull_left), (stiff_right, pull_right)] = pair(wheels, rims, |wheel, rim| {
        (
            wheel.coefficient * (1.0 - rim.share),
            wheel.coefficient * rim.offset,
        )
    });
    let a11 = dt.mul_add(stiff_left + stiff_right, mass);
    let a12 = dt * h * (stiff_right - stiff_left);
    let a22 = (dt * h * h).mul_add(stiff_left + stiff_right, yaw_inertia);
    let b1 = mass.mul_add(
        start.vx,
        dt * mass.mul_add(start.vy * start.omega, pull_left + pull_right),
    );
    let b2 = yaw_inertia.mul_add(start.omega, dt * h * (pull_right - pull_left));
    let det = a11.mul_add(a22, -a12 * a12);
    debug_assert!(det > 0.0, "the step's matrix is positive definite");
    let vx = b1.mul_add(a22, -a12 * b2) / det;
    let omega = a11.mul_add(b2, -a12 * b1) / det;
    let [coefficient_left, coefficient_right] = wheels.map(|wheel| wheel.coefficient);
    let vy = mass * dt.mul_add(-start.vx * start.omega, start.vy)
        / dt.mul_add(coefficient_left + coefficient_right, mass);
    let [rim_left, rim_right] = rims;
    Motion {
        vx,
        vy,
        omega,
        rims: [rim_left.at(vx - h * omega), rim_right.at(vx + h * omega)],
    }
}

/// The motion after a step of `wheels` from `start`.
///
/// A motor holds its rim to the acceleration asked while its force allows. Past that it pushes with its most force,
/// and its rim turns as the push and the patch's pull leave it.
fn driven(tyres: &Tyres, start: &Motion, wheels: [Wheel; 2]) -> Motion {
    let mut rims = wheels.map(|wheel| Rim::held(tyres, wheel));
    let mut motion = solve(tyres, start, wheels, rims);
    // a motor once at its most force stays there, so two more solves settle both
    for _ in 0..2 {
        let slips = motion.slips(tyres.half_track);
        let next = pair(
            pair(wheels, rims, |wheel, rim| (wheel, rim)),
            slips,
            |(wheel, rim), slip| {
                let force = RIM_MASS_KG.mul_add(wheel.accel, -wheel.coefficient * slip.0);
                let (low, high) = wheel.force;
                if rim.pushed || (low..=high).contains(&force) {
                    rim
                } else {
                    Rim::pushed(tyres, wheel, force.clamp(low, high))
                }
            },
        );
        if next.map(|rim| rim.pushed) == rims.map(|rim| rim.pushed) {
            break;
        }
        rims = next;
        motion = solve(tyres, start, wheels, rims);
    }
    motion
}

/// One step of a sliding robot from `start`, its patches sliding or sticking as `sliding` says, the motors asked
/// for what `servo` says.
///
/// The motors' servos run on the rims and the gyroscope. The rims' mean follows the forward speed asked. Their
/// difference follows the one the yaw rate asked rolls at, plus [`yaw_gain_m`] per rad/s the body turns slower than
/// asked. Each closes in the speed servo's time, the turn first where a rim's acceleration is capped, and no rim
/// turns faster than its motor can.
pub(super) fn step(tyres: &Tyres, start: &Motion, sliding: &mut [bool; 2], servo: &Servo) -> Slid {
    let h = tyres.half_track;
    let slips = start.slips(h);
    *sliding = pair(*sliding, slips, |slid, slip| {
        slides(tyres, magnitude(slip), slid)
    });
    let coefficients = pair(*sliding, slips, |sliding, slip| {
        coefficient(tyres, slip, sliding)
    });
    let accel = rim_accel(tyres, start, servo, yaw_gain_m(tyres, coefficients, slips));
    let mut wheels = pair(
        pair(start.rims, coefficients, |rim, coefficient| {
            (rim, coefficient)
        }),
        accel,
        |(rim, coefficient), accel| Wheel {
            rim,
            coefficient,
            accel,
            force: wheel_force_bounds(tyres.wheel_force_max, rim),
        },
    );
    let mut motion = driven(tyres, start, wheels);
    for _ in 1..FRICTION_PASSES {
        let coefficients = pair(*sliding, motion.slips(h), |sliding, slip| {
            coefficient(tyres, slip, sliding)
        });
        wheels = pair(wheels, coefficients, |wheel, coefficient| Wheel {
            coefficient,
            ..wheel
        });
        motion = driven(tyres, start, wheels);
    }
    let [(fx_left, fy_left), (fx_right, fy_right)] =
        pair(wheels, motion.slips(h), |wheel, slip| {
            (-wheel.coefficient * slip.0, -wheel.coefficient * slip.1)
        });
    Slid {
        motion,
        force: (fx_left + fx_right, fy_left + fy_right),
    }
}
