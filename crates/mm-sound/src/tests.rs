use core::f64::consts::TAU;

use mm_core::cad::CadModel;
use mm_core::physics::RobotProfile;
use mm_core::quantity::Force;
use mm_core::record::Acoustics;
use mm_core::sensor::Pose;
use mm_tape::RobotAt;

use crate::SAMPLE_RATE_HZ;
use crate::run::{RunSound, Setup};

const PHYSICS_HZ: u64 = 1_000;
const FS: usize = SAMPLE_RATE_HZ as usize;

/// The robot at rest, at step `step`.
fn standing(step: u64) -> RobotAt {
    RobotAt {
        step,
        pose: Pose {
            x_m: 0.09,
            y_m: 0.09,
            yaw_rad: 0.0,
        },
        forward_mps: 0.0,
        lateral_mps: 0.0,
        yaw_rate_rps: 0.0,
        lateral_g: 0.0,
        traction_use: 0.0,
        slip_angle_deg: 0.0,
        slipping: false,
        wall_contact: false,
        wall_hits: 0,
        status: String::new(),
    }
}

/// `n` steps at `speed_mps(step)`, straight ahead.
fn driving(n: u64, speed_mps: impl Fn(u64) -> f32) -> Vec<RobotAt> {
    (0..n)
        .map(|k| RobotAt {
            forward_mps: speed_mps(k),
            ..standing(k)
        })
        .collect()
}

/// The setup of the classic mouse with `acoustics`.
fn setup(acoustics: Acoustics) -> Setup {
    Setup {
        robot: RobotProfile {
            acoustics,
            ..RobotProfile::default()
        },
        cad: CadModel::default_classic_chassis(),
        physics_hz: PHYSICS_HZ,
    }
}

/// Acoustics with every level 0 but those `keep` sets.
fn only(keep: impl FnOnce(&mut Acoustics)) -> Acoustics {
    let zero = mm_core::quantity::Ratio::bounded(0.0);
    let mut a = Acoustics {
        motor_level: zero,
        pwm_level: zero,
        fan_level: zero,
        scrub_level: zero,
        knock_level: zero,
        buzzer_level: zero,
        ..Acoustics::default()
    };
    keep(&mut a);
    a
}

/// The sound of `robots`, a run of `setup` with its goal arrivals at `goals`, from step `from` on.
fn render_from(setup: &Setup, robots: &[RobotAt], goals: &[u64], from: u64) -> Vec<f32> {
    let sound = RunSound::new(setup, 0..robots.len() as u64, goals, true);
    let mut stream = sound.stream(from);
    let read = |steps: core::ops::Range<u64>| {
        Ok(robots
            .get(steps.start as usize..steps.end as usize)
            .expect("steps of the run")
            .to_vec())
    };
    let mut out = vec![0.0; (sound.samples() - sound.sample_at(from)) as usize + 100];
    let n = stream.read_from(&read, &mut out).unwrap();
    out.truncate(n);
    out
}

fn render(setup: &Setup, robots: &[RobotAt]) -> Vec<f32> {
    render_from(setup, robots, &[], 0)
}

/// The power of `x`, `fs` samples a second, at `hz`: Goertzel's single bin.
fn power_at(x: &[f32], hz: f64, fs: f64) -> f64 {
    let w = TAU * hz / fs;
    let coeff = 2.0 * w.cos();
    let (mut s1, mut s2) = (0.0, 0.0);
    for &v in x {
        let s = f64::from(v) + coeff * s1 - s2;
        s2 = s1;
        s1 = s;
    }
    (s1 * s1 + s2 * s2 - coeff * s1 * s2) / (x.len() as f64).powi(2)
}

/// The frequency from `lo` to `hi` where `x` is strongest: a coarse scan, then a fine one around its peak.
fn peak_hz(x: &[f32], lo: f64, hi: f64) -> f64 {
    peak_hz_at(x, lo, hi, FS as f64)
}

/// [`peak_hz`] of `x` at `fs` samples a second.
fn peak_hz_at(x: &[f32], lo: f64, hi: f64, fs: f64) -> f64 {
    let best = |from: f64, to: f64, step: f64| {
        let mut best = (from, 0.0);
        let mut hz = from;
        while hz <= to {
            let p = power_at(x, hz, fs);
            if p > best.1 {
                best = (hz, p);
            }
            hz += step;
        }
        best.0
    };
    let coarse = best(lo, hi, 1.0);
    best(coarse - 1.0, coarse + 1.0, 0.1)
}

fn rms(x: &[f32]) -> f64 {
    (x.iter().map(|&v| f64::from(v).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt()
}

/// Samples of seconds `from` to `to`.
fn span(x: &[f32], from: f64, to: f64) -> &[f32] {
    x.get((from * FS as f64) as usize..(to * FS as f64) as usize)
        .expect("seconds of the sound")
}

/// The gear-mesh frequency of the default acoustics at `speed_mps`: the wheel's turns a second times 40 teeth.
fn mesh_hz(speed_mps: f64) -> f64 {
    speed_mps / (TAU * 0.012) * 40.0
}

#[test]
fn the_whine_follows_the_wheel_speed() {
    let s = setup(only(|a| {
        a.motor_level = mm_core::quantity::Ratio::bounded(1.0);
    }));
    for speed in [0.5, 1.0, 2.0, 3.0] {
        let sound = render(&s, &driving(1_000, |_| speed as f32));
        let peak = peak_hz(span(&sound, 0.3, 0.8), 100.0, 4_000.0);
        let want = mesh_hz(speed);
        assert!(
            (peak - want).abs() < want * 0.005,
            "{speed} m/s: the whine peaks at {peak} Hz, the mesh is at {want} Hz"
        );
    }
}

#[test]
fn at_another_rate_the_whine_sounds_at_the_same_pitch() {
    let s = setup(only(|a| {
        a.motor_level = mm_core::quantity::Ratio::bounded(1.0);
    }));
    let robots = driving(1_000, |_| 2.0);
    let rate = core::num::NonZeroU32::new(44_100).expect("above 0");
    let sound = RunSound::new(&s, 0..1_000, &[], true).at_rate(rate);
    assert_eq!(
        sound.samples(),
        (999 * 44_100_u64).div_ceil(1_000) + 44_100 / 4,
        "to the end beep's end, 0.25 s past the last step"
    );
    let mut out = vec![0.0; sound.samples() as usize];
    let read = |steps: core::ops::Range<u64>| {
        Ok(robots
            .get(steps.start as usize..steps.end as usize)
            .expect("steps of the run")
            .to_vec())
    };
    let n = sound.into_stream(0).read_from(&read, &mut out).unwrap();
    assert_eq!(n, out.len());
    let fs = 44_100.0;
    let peak = peak_hz_at(
        out.get(13_230..35_280).expect("0.3 s to 0.8 s"),
        100.0,
        4_000.0,
        fs,
    );
    let want = mesh_hz(2.0);
    assert!(
        (peak - want).abs() < want * 0.005,
        "the whine peaks at {peak} Hz at 44.1 kHz, the mesh is at {want} Hz"
    );
}

#[test]
fn a_robot_standing_still_is_silent() {
    let quiet = Acoustics {
        buzzer_level: mm_core::quantity::Ratio::bounded(0.0),
        ..Acoustics::default()
    };
    let sound = render(&setup(quiet), &driving(500, |_| 0.0));
    assert_eq!(
        sound.len(),
        499 * 48 + FS / 4,
        "from the first step to the end beep's end"
    );
    assert!(sound.iter().all(|&x| x == 0.0), "no sound at all");
}

#[test]
fn a_fan_whines_while_the_robot_stands() {
    let mut s = setup(only(|a| {
        a.fan_level = mm_core::quantity::Ratio::bounded(1.0);
    }));
    s.robot.downforce = Force::bounded(0.15);
    let sound = render(&s, &driving(1_000, |_| 0.0));
    let peak = peak_hz(span(&sound, 0.6, 0.95), 1_000.0, 6_000.0);
    assert!(
        (peak - 3_500.0).abs() < 20.0,
        "7 blades at 500 turns a second: {peak} Hz"
    );
    s.robot.downforce = Force::bounded(0.0);
    let none = render(&s, &driving(1_000, |_| 0.0));
    assert!(none.iter().all(|&x| x == 0.0), "no downforce, no fan");
}

#[test]
fn the_whine_is_louder_while_the_motors_push() {
    let s = setup(only(|a| {
        a.motor_level = mm_core::quantity::Ratio::bounded(1.0);
    }));
    let cruise = render(&s, &driving(1_000, |_| 1.0));
    // rising at 6 m/s²
    let pushing = render(&s, &driving(1_000, |k| 0.5 + 6.0 * k as f32 / 1_000.0));
    let (calm, loud) = (rms(span(&cruise, 0.2, 0.3)), rms(span(&pushing, 0.2, 0.3)));
    assert!(
        loud > 2.0 * calm,
        "accelerating {loud} against cruising {calm}"
    );
}

#[test]
fn a_wall_contact_knocks_at_its_step_harder_at_a_faster_impact() {
    let s = setup(only(|a| {
        a.knock_level = mm_core::quantity::Ratio::bounded(1.0);
    }));
    let knock = |impact_mps: f32| {
        let mut robots = driving(1_000, |_| 0.0);
        robots.get_mut(499).expect("step 499").forward_mps = impact_mps;
        for r in robots.iter_mut().skip(500) {
            r.wall_contact = true;
        }
        render(&s, &robots)
    };
    let hard = knock(1.0);
    assert!(
        span(&hard, 0.0, 0.5).iter().all(|&x| x == 0.0),
        "nothing before the contact"
    );
    let ring = rms(span(&hard, 0.5, 0.51));
    assert!(ring > 0.02, "the knock rings: {ring}");
    let later = rms(span(&hard, 0.7, 0.71));
    assert!(later < ring / 10.0, "and dies away: {later} 200 ms on");
    let soft = rms(span(&knock(0.2), 0.5, 0.51));
    assert!(
        soft < ring / 2.0,
        "a slower impact knocks softer: {soft} against {ring}"
    );
}

#[test]
fn the_tyres_scrub_only_while_they_slide() {
    let s = setup(only(|a| {
        a.scrub_level = mm_core::quantity::Ratio::bounded(1.0);
    }));
    let mut robots = driving(1_000, |_| 1.0);
    for r in robots.iter_mut().skip(300).take(300) {
        r.slipping = true;
        r.slip_angle_deg = 8.0;
        r.lateral_mps = 0.2;
    }
    let sound = render(&s, &robots);
    assert!(
        span(&sound, 0.0, 0.299).iter().all(|&x| x == 0.0),
        "grip: no scrub"
    );
    assert!(rms(span(&sound, 0.35, 0.55)) > 0.01, "sliding: scrub");
    assert!(
        rms(span(&sound, 0.85, 0.99)) < 1e-4,
        "grip again: the scrub has died away"
    );
}

#[test]
fn the_buzzer_beeps_at_the_start_and_twice_at_a_goal() {
    let s = setup(only(|a| {
        a.buzzer_level = mm_core::quantity::Ratio::bounded(1.0);
    }));
    let robots = driving(2_000, |_| 0.0);
    let sound = render_from(&s, &robots, &[1_000], 0);
    let loud = |from: f64, to: f64| rms(span(&sound, from, to)) > 0.05;
    assert!(loud(0.01, 0.05), "the start beep");
    assert!(!loud(0.5, 0.9), "quiet between");
    assert!(
        loud(1.01, 1.06) && loud(1.13, 1.18),
        "two beeps at the goal"
    );
    assert!(!loud(1.075, 1.115), "a gap between them");
    assert!(!loud(1.5, 1.995), "quiet up to the last step");
    assert!(
        loud(2.004, 2.24),
        "the long beep that ends the run, after its last step"
    );
    assert_eq!(
        sound.len(),
        1_999 * FS / 1_000 + FS / 4,
        "the sound ends with it"
    );
    let peak = peak_hz(span(&sound, 1.01, 1.06), 1_000.0, 8_000.0);
    assert!(
        (peak - 4_000.0).abs() < 25.0,
        "at the buzzer's 4 kHz: {peak} Hz"
    );
}

#[test]
fn a_run_sounds_the_same_every_time_and_from_any_step_to_its_end() {
    let s = setup(Acoustics::default());
    let robots = driving(1_500, |k| (k as f32 / 500.0).min(2.0));
    let one = render(&s, &robots);
    assert_eq!(one, render(&s, &robots), "the same bits");
    assert!(one.iter().all(|x| x.is_finite() && x.abs() <= 1.0));
    let tail = render_from(&s, &robots, &[], 1_000);
    assert_eq!(tail.len(), one.len() - 1_000 * 48, "from step 1000 on");
}
