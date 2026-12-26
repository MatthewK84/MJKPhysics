//! Damping the swing of a slung load, Eqs. (MRC-18) and (MRC-19)
//! ([#59](https://github.com/MatthewK84/MJKPhysics/issues/59)).

use mjk_control::multirotor::{FlatOutput, Setpoint, SlungLoad, damp_swing};
use mjk_math::{Vec3, World};

const G: f64 = 9.806_65;
const LENGTH_M: f64 = 2.0;
/// `2 ζ √(g / L)` for a ratio of 0.25.
const RATIO: f64 = 0.25;

const HERE: Setpoint = Setpoint::Position {
    position_m: Vec3::new(1.0, 2.0, -3.0),
    yaw_rad: 0.4,
};

const fn load(
    offset_w: Vec3<World>,
    velocity_w: Vec3<World>,
    swinging_w: Vec3<World>,
) -> SlungLoad {
    SlungLoad {
        offset_w,
        velocity_w,
        swinging_w,
        length_m: LENGTH_M,
    }
}

fn tracked(setpoint: Setpoint) -> FlatOutput {
    match setpoint {
        Setpoint::Track(point) => point,
        _ => FlatOutput::hold(Vec3::zero(), f64::NAN),
    }
}

/// The position drifts against the load's velocity, the velocity along its offset, and the
/// acceleration along its rate; none of them up or down.
#[test]
fn the_setpoint_drifts_after_the_load() {
    let swinging = load(
        Vec3::new(0.3, -0.2, 1.9),
        Vec3::new(0.5, 0.7, 0.1),
        Vec3::new(-0.4, 0.6, 0.2),
    );
    let gain = 0.5 * (G / LENGTH_M).sqrt();
    let point = tracked(damp_swing(HERE, RATIO, &swinging, G));
    let slow = gain * LENGTH_M / G;
    let position = Vec3::new(1.0 - 0.5 * slow, 2.0 - 0.7 * slow, -3.0);
    assert!((point.position_m - position).norm() < 1e-15);
    let velocity = Vec3::new(0.3 * gain, -0.2 * gain, 0.0);
    assert!((point.velocity_m_s - velocity).norm() < 1e-15);
    let acceleration = Vec3::new(-0.4 * gain, 0.6 * gain, 0.0);
    assert!((point.acceleration_m_s2 - acceleration).norm() < 1e-15);
    assert!((point.yaw_rad - 0.4).abs() < 1e-15);
    let along = Setpoint::Velocity {
        velocity_m_s: Vec3::new(1.0, 0.0, 2.0),
        yaw_rad: 0.4,
    };
    let drifting = Setpoint::Velocity {
        velocity_m_s: Vec3::new(1.0, 0.0, 2.0) + velocity,
        yaw_rad: 0.4,
    };
    assert_eq!(damp_swing(along, RATIO, &swinging, G), drifting);
}

/// A load that follows a track without swinging lags by the track's acceleration and is left alone.
#[test]
fn a_load_that_only_follows_is_left_alone() {
    let slowness_s2 = LENGTH_M / G;
    let point = FlatOutput {
        velocity_m_s: Vec3::new(3.0, -1.0, 0.5),
        acceleration_m_s2: Vec3::new(1.0, 2.0, 0.3),
        jerk_m_s3: Vec3::new(-0.7, 0.4, 0.1),
        ..FlatOutput::hold(Vec3::new(5.0, 6.0, -7.0), 1.0)
    };
    let following = load(
        point.acceleration_m_s2 * -slowness_s2,
        point.velocity_m_s,
        point.jerk_m_s3 * -slowness_s2,
    );
    let same = tracked(damp_swing(Setpoint::Track(point), 1.0, &following, G));
    assert!((same.position_m - point.position_m).norm() < 1e-15);
    assert!((same.velocity_m_s - point.velocity_m_s).norm() < 1e-15);
    assert!((same.acceleration_m_s2 - point.acceleration_m_s2).norm() < 1e-15);
    assert_eq!(same.jerk_m_s3, point.jerk_m_s3);
}

/// Angles and rates have nothing to drift.
#[test]
fn attitudes_stay_as_they_are() {
    let swinging = load(Vec3::new(0.3, 0.0, 1.9), Vec3::zero(), Vec3::zero());
    let [roll_rad, pitch_rad, yaw_rate_rad_s] = [0.1, 0.2, 0.3];
    let setpoints = [
        Setpoint::Acro {
            rates_rad_s: Vec3::new(1.0, 2.0, 3.0),
            thrust_n: 4.0,
        },
        Setpoint::Angle {
            roll_rad,
            pitch_rad,
            yaw_rate_rad_s,
            thrust_n: 4.0,
        },
        Setpoint::AltitudeHold {
            roll_rad,
            pitch_rad,
            yaw_rate_rad_s,
            climb_m_s: 1.0,
        },
    ];
    for setpoint in setpoints {
        assert_eq!(damp_swing(setpoint, RATIO, &swinging, G), setpoint);
    }
}

/// A vehicle that follows its setpoint exactly gives the swing the damping ratio asked for: the
/// amplitude falls by `exp(−2πζ/√(1 − ζ²))` a swing.
#[test]
fn a_swing_dies_out_at_the_ratio_asked_for() {
    let dt_s = 1e-5;
    let (mut offset, mut rate) = (0.01, 0.0);
    let mut peaks = Vec::new();
    for _ in 0..1_500_000 {
        let swinging = load(
            Vec3::new(offset, 0.0, LENGTH_M),
            Vec3::zero(),
            Vec3::new(rate, 0.0, 0.0),
        );
        let point = tracked(damp_swing(HERE, RATIO, &swinging, G));
        let before = rate;
        rate += (-G / LENGTH_M * offset - point.acceleration_m_s2.x) * dt_s;
        offset += rate * dt_s;
        if before > 0.0 && rate <= 0.0 {
            peaks.push(offset);
        }
    }
    let falls = peaks.windows(2).filter_map(|pair| match pair {
        [one, next] => Some(libm::log(one / next)),
        _ => None,
    });
    let wanted = core::f64::consts::TAU * RATIO / (1.0 - RATIO * RATIO).sqrt();
    let mut count = 0;
    for fall in falls {
        assert!((fall - wanted).abs() < 1e-3 * wanted, "{fall} {wanted}");
        count += 1;
    }
    assert!(count >= 3, "{count} swings");
}
