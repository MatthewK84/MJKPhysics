//! The cascaded controller's loops (#26), each against what its equation says: the PID's
//! terms, filter, clamp and hold; the rate loop's moment; the attitude error's split and the
//! rates it asks for, tilt first; the attitude that points the thrust; the thrust vector's
//! limits; the position loop's limits; missions; and the gains read by name.

use mjk_control::multirotor::{
    AttitudeGains, Cascade, Feedback, FlatOutput, GAIN_NAMES, GainError, GainKind, Gains,
    MIN_THRUST_FRACTION, Mission, Pid, PidGains, PositionGains, RateLoop, Setpoint, ThrustLimits,
    VehicleLimits, VelocityLoop, Waypoint, attitude_for_thrust, attitude_rates, gain_kind,
    split_error, thrust_vector, velocity_for_position,
};
use mjk_dynamics::RigidBodyState;
use mjk_math::{Body, EulerAngles, Mat3, Quat, Rotation, UnitQuat, Vec3, World};

const DT_S: f64 = 0.002;
const G_M_S2: f64 = 9.806_65;

fn same(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance
}

fn same_vec<F: mjk_math::Frame>(a: Vec3<F>, b: Vec3<F>, tolerance: f64) -> bool {
    (a - b).norm() <= tolerance
}

fn pid(p: f64, i: f64, d: f64) -> PidGains {
    PidGains {
        p,
        i,
        d,
        ff: 0.0,
        integral_limit: 10.0,
        d_cutoff_hz: 0.0,
    }
}

/// The Hamilton product, written out here rather than taken from the library.
fn product(a: Quat, b: Quat) -> Quat {
    Quat::new(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    )
}

/// The rotation `q` stands for; the identity for a quaternion that is not one.
fn rotation(q: Quat) -> Rotation<World, Body> {
    UnitQuat::new(q).map_or_else(Rotation::identity, Rotation::from_unit_quat)
}

#[test]
fn the_pid_output_is_proportional_plus_the_integral_so_far() {
    let gains = pid(2.0, 5.0, 0.0);
    let mut axis = Pid::new();
    assert!(same(axis.update(&gains, 3.0, 0.0, DT_S, false), 6.0, 1e-15));
    // The first step's integral, 5 · 3 · 0.002 = 0.03, shows from the second step on.
    assert!(same(axis.integral(), 0.03, 1e-15));
    assert!(same(
        axis.update(&gains, 3.0, 0.0, DT_S, false),
        6.03,
        1e-15
    ));
}

#[test]
fn the_integral_stops_at_its_limit_and_holds_when_told() {
    let gains = PidGains {
        integral_limit: 0.05,
        ..pid(0.0, 5.0, 0.0)
    };
    let mut axis = Pid::new();
    for _ in 0..10 {
        axis.update(&gains, 3.0, 0.0, DT_S, false);
    }
    assert!(same(axis.integral(), 0.05, 1e-15));
    let mut down = Pid::new();
    for _ in 0..10 {
        down.update(&gains, -3.0, 0.0, DT_S, false);
    }
    assert!(same(down.integral(), -0.05, 1e-15));
    let mut held = Pid::new();
    held.update(&gains, 1.0, 0.0, DT_S, false);
    held.update(&gains, 1.0, 0.0, DT_S, true);
    assert!(same(held.integral(), 0.01, 1e-15));
}

#[test]
fn the_derivative_acts_on_the_measurement() {
    let gains = pid(0.0, 0.0, 0.5);
    let mut axis = Pid::new();
    assert!(same(axis.update(&gains, 0.0, 1.0, DT_S, false), 0.0, 0.0));
    // A setpoint step gives no kick; a measurement rising 0.01 per step, 5 per second, gives
    // −0.5 · 5.
    assert!(same(
        axis.update(&gains, 7.0, 1.01, DT_S, false),
        -2.5,
        1e-9
    ));
}

#[test]
fn the_derivative_filter_is_first_order_at_its_cutoff() {
    let gains = PidGains {
        d_cutoff_hz: 30.0,
        ..pid(0.0, 0.0, 1.0)
    };
    let weight = DT_S / (DT_S + 1.0 / (2.0 * core::f64::consts::PI * 30.0));
    let mut axis = Pid::new();
    axis.update(&gains, 0.0, 0.0, DT_S, false);
    let first = axis.update(&gains, 0.0, 0.01, DT_S, false);
    assert!(same(first, -5.0 * weight, 1e-12), "{first}");
    let second = axis.update(&gains, 0.0, 0.02, DT_S, false);
    let filtered = 5.0 * weight + weight * (5.0 - 5.0 * weight);
    assert!(same(second, -filtered, 1e-12), "{second}");
}

#[test]
fn feedforward_scales_the_setpoint() {
    let gains = PidGains {
        ff: 0.25,
        ..pid(0.0, 0.0, 0.0)
    };
    assert!(same(
        Pid::new().update(&gains, 4.0, 4.0, DT_S, false),
        1.0,
        0.0
    ));
}

#[test]
fn the_rate_loop_gives_inertia_times_acceleration_plus_the_gyroscopic_moment() {
    let inertia = Mat3::<Body>::from_diagonal([0.01, 0.02, 0.03]);
    let gains = [
        pid(100.0, 0.0, 0.0),
        pid(200.0, 0.0, 0.0),
        pid(50.0, 0.0, 0.0),
    ];
    let mut rate = RateLoop::new();
    let step = rate.update(
        &gains,
        Vec3::new(1.0, 1.0, 1.0),
        Vec3::zero(),
        inertia,
        DT_S,
        [false; 3],
    );
    assert!(same_vec(step, Vec3::new(1.0, 4.0, 1.5), 1e-12), "{step:?}");
    let omega = Vec3::<Body>::new(0.0, 2.0, 3.0);
    let held = RateLoop::new().update(&gains, omega, omega, inertia, DT_S, [false; 3]);
    // ω × Jω = (2 · 0.09 − 3 · 0.04, 0, 0).
    assert!(same_vec(held, Vec3::new(0.06, 0.0, 0.0), 1e-15), "{held:?}");
}

#[test]
fn the_rate_loop_holds_the_integrals_it_is_told_to() {
    let gains = [pid(0.0, 10.0, 0.0); 3];
    let mut rate = RateLoop::new();
    let inertia = Mat3::<Body>::identity();
    rate.update(
        &gains,
        Vec3::new(1.0, 1.0, 1.0),
        Vec3::zero(),
        inertia,
        DT_S,
        [true, false, true],
    );
    let [roll, pitch, yaw] = rate.integrals();
    assert!(same(roll, 0.0, 0.0) && same(pitch, 0.02, 1e-15) && same(yaw, 0.0, 0.0));
}

#[test]
fn the_error_splits_into_tilt_then_yaw() {
    for (tilt_rad, axis_rad, yaw_rad) in [(0.3, 0.2, 0.7), (1.2, -2.0, -2.5), (0.0, 0.0, 1.0)] {
        let half = tilt_rad / 2.0;
        let (ux, uy) = (libm::cos(axis_rad), libm::sin(axis_rad));
        let tilt = Quat::new(
            libm::cos(half),
            libm::sin(half) * ux,
            libm::sin(half) * uy,
            0.0,
        );
        let yaw = Quat::new(libm::cos(yaw_rad / 2.0), 0.0, 0.0, libm::sin(yaw_rad / 2.0));
        let (b, c, z) = split_error(product(tilt, yaw));
        assert!(same(b, tilt.x, 1e-15) && same(c, tilt.y, 1e-15), "{b} {c}");
        assert!(same(z, yaw.z, 1e-15), "{z}");
    }
    // A half-turn tilt has no yaw part to take.
    let (b, c, z) = split_error(Quat::new(0.0, 0.6, 0.8, 0.0));
    assert!(same(b, 0.6, 0.0) && same(c, 0.8, 0.0) && same(z, 0.0, 0.0));
}

fn attitude_gains() -> AttitudeGains {
    AttitudeGains {
        tilt_p: 10.0,
        yaw_p: 4.0,
        max_tilt_rate_rad_s: 50.0,
        max_yaw_rate_rad_s: 50.0,
    }
}

#[test]
fn attitude_rates_correct_the_tilt_and_the_yaw_apart() {
    let tilt = Quat::new(libm::cos(0.05), libm::sin(0.05), 0.0, 0.0);
    let yaw = Quat::new(libm::cos(0.3), 0.0, 0.0, libm::sin(0.3));
    let setpoint = rotation(product(tilt, yaw));
    let rates = attitude_rates(&attitude_gains(), Rotation::identity(), setpoint, 0.5);
    let wanted = Vec3::new(20.0 * libm::sin(0.05), 0.0, 8.0 * libm::sin(0.3) + 0.5);
    assert!(same_vec(rates, wanted, 1e-12), "{rates:?}");
    // The same error seen from another attitude asks for the same body rates.
    let current = Quat::new(0.8, 0.0, 0.6, 0.0);
    let moved = rotation(product(current, product(tilt, yaw)));
    let turned = attitude_rates(&attitude_gains(), rotation(current), moved, 0.5);
    assert!(same_vec(turned, wanted, 1e-12), "{turned:?}");
}

#[test]
fn attitude_rates_take_the_shorter_way_and_respect_their_limits() {
    let gains = AttitudeGains {
        max_tilt_rate_rad_s: 2.0,
        max_yaw_rate_rad_s: 1.0,
        ..attitude_gains()
    };
    let far = rotation(Quat::new(-0.9, 0.3, -0.3, 0.0));
    let rates = attitude_rates(&gains, Rotation::identity(), far, 0.0);
    assert!(rates.x < 0.0 && rates.y > 0.0, "{rates:?}");
    assert!(same(libm::hypot(rates.x, rates.y), 2.0, 1e-12), "{rates:?}");
    let yawed = rotation(Quat::new(libm::cos(1.0), 0.0, 0.0, libm::sin(1.0)));
    let yaw = attitude_rates(&gains, Rotation::identity(), yawed, 0.0);
    assert!(same(yaw.z, 1.0, 0.0), "{yaw:?}");
    let back = attitude_rates(&gains, Rotation::identity(), Rotation::identity(), -3.0);
    assert!(same(back.z, -1.0, 0.0), "{back:?}");
}

#[test]
fn the_attitude_points_the_thrust_and_keeps_the_heading() {
    let level = attitude_for_thrust(Vec3::new(0.0, 0.0, -9.0), 0.4)
        .unwrap()
        .to_euler();
    assert!(same(level.roll_rad, 0.0, 1e-15) && same(level.pitch_rad, 0.0, 1e-15));
    assert!(same(level.yaw_rad, 0.4, 1e-15));
    for (thrust, yaw_rad) in [
        ((3.0, 0.0, -9.0), 0.0),
        ((-2.0, 4.0, -6.0), 1.0),
        ((1.0, 1.0, 5.0), -2.0),
    ] {
        let thrust_w = Vec3::<World>::new(thrust.0, thrust.1, thrust.2);
        let attitude = attitude_for_thrust(thrust_w, yaw_rad).unwrap();
        let axis = attitude.rotate(Vec3::new(0.0, 0.0, -1.0));
        assert!(
            same_vec(axis, thrust_w / thrust_w.norm(), 1e-12),
            "{axis:?}"
        );
        // The nose lies in the vertical plane of the heading, pointing forward along it.
        let nose = attitude.rotate(Vec3::new(1.0, 0.0, 0.0));
        let right = Vec3::<World>::new(-libm::sin(yaw_rad), libm::cos(yaw_rad), 0.0);
        assert!(same(nose.dot(right), 0.0, 1e-12), "{nose:?}");
    }
    assert!(attitude_for_thrust(Vec3::zero(), 0.0).is_none());
    assert!(attitude_for_thrust(Vec3::new(f64::NAN, 0.0, -1.0), 0.0).is_none());
    assert!(attitude_for_thrust(Vec3::new(0.0, 1.0, 0.0), 0.0).is_none());
}

fn limits() -> ThrustLimits {
    ThrustLimits {
        mass_kg: 2.0,
        max_thrust_n: 40.0,
        max_tilt_rad: 0.6,
        gravity_m_s2: G_M_S2,
    }
}

#[test]
fn the_thrust_vector_is_acceleration_less_gravity_within_limits() {
    let hover = thrust_vector(Vec3::new(1.0, -0.5, -2.0), &limits());
    assert!(same_vec(
        hover.specific_force_w,
        Vec3::new(1.0, -0.5, -G_M_S2 - 2.0),
        1e-15
    ));
    assert!(!hover.tilt_limited && !hover.thrust_limited);
    let climb = thrust_vector(Vec3::new(0.0, 0.0, -50.0), &limits());
    assert!(same(climb.specific_force_w.z, -20.0, 1e-15) && climb.thrust_limited);
    let dive = thrust_vector(Vec3::new(0.0, 0.0, 50.0), &limits());
    assert!(same(
        dive.specific_force_w.z,
        -20.0 * MIN_THRUST_FRACTION,
        1e-15
    ));
    assert!(dive.thrust_limited);
}

#[test]
fn the_horizontal_part_gives_way_to_the_tilt_and_the_thrust() {
    let tilted = thrust_vector(Vec3::new(30.0, 40.0, 0.0), &limits());
    let horizontal = libm::hypot(tilted.specific_force_w.x, tilted.specific_force_w.y);
    assert!(same(horizontal, G_M_S2 * libm::tan(0.6), 1e-12) && tilted.tilt_limited);
    assert!(same(
        tilted.specific_force_w.x / tilted.specific_force_w.y,
        0.75,
        1e-12
    ));
    let near_full = thrust_vector(Vec3::new(30.0, 0.0, -9.0), &limits());
    let up = G_M_S2 + 9.0;
    let left = (400.0 - up * up).sqrt();
    assert!(same(near_full.specific_force_w.x, left, 1e-12) && near_full.tilt_limited);
    assert!(same(near_full.specific_force_w.norm(), 20.0, 1e-12));
}

#[test]
fn the_velocity_loop_holds_what_was_cut() {
    let gains = (&pid(1.0, 2.0, 0.0), &pid(1.0, 2.0, 0.0));
    let mut velocity = VelocityLoop::new();
    let far = Vec3::<World>::new(100.0, 0.0, 0.1);
    let cut = velocity.update(
        gains,
        far,
        Vec3::zero(),
        Vec3::zero(),
        0.02,
        &limits(),
        false,
    );
    assert!(cut.tilt_limited);
    let [north, _, first_down] = velocity.integrals();
    assert!(same(first_down, 0.004, 1e-15), "{first_down}");
    velocity.update(
        gains,
        far,
        Vec3::zero(),
        Vec3::zero(),
        0.02,
        &limits(),
        true,
    );
    let [north_after, east, down] = velocity.integrals();
    assert!(same(north_after, north, 0.0) && same(east, 0.0, 0.0));
    assert!(
        same(down, first_down, 0.0),
        "the vertical integral holds when told: {down}"
    );
    let mut free = VelocityLoop::new();
    let small = Vec3::<World>::new(0.1, 0.0, 0.1);
    free.update(
        gains,
        small,
        Vec3::zero(),
        Vec3::zero(),
        0.02,
        &limits(),
        false,
    );
    let [n, _, d] = free.integrals();
    assert!(same(n, 0.004, 1e-15) && same(d, 0.004, 1e-15));
}

#[test]
fn the_vertical_loop_alone_holds_when_told_or_when_last_cut() {
    let gains = pid(1.0, 2.0, 0.0);
    let mut velocity = VelocityLoop::new();
    let output = velocity.update_vertical(&gains, 1.0, 0.0, 0.02, false);
    assert!(same(output, 1.0, 0.0));
    velocity.update_vertical(&gains, 1.0, 0.0, 0.02, true);
    velocity.set_vertical_limited(true);
    velocity.update_vertical(&gains, 1.0, 0.0, 0.02, false);
    let [_, _, held] = velocity.integrals();
    assert!(same(held, 0.04, 1e-15), "{held}");
    velocity.set_vertical_limited(false);
    velocity.update_vertical(&gains, 1.0, 0.0, 0.02, false);
    let [_, _, moved] = velocity.integrals();
    assert!(same(moved, 0.08, 1e-15), "{moved}");
}

#[test]
fn the_position_loop_keeps_to_its_speeds() {
    let gains = PositionGains {
        xy_p: 2.0,
        z_p: 1.0,
        max_speed_xy_m_s: 5.0,
        max_climb_m_s: 3.0,
        max_descent_m_s: 1.0,
    };
    let near = velocity_for_position(
        &gains,
        Vec3::new(1.0, -0.5, 0.2),
        Vec3::zero(),
        Vec3::new(0.5, 0.25, 0.1),
    );
    assert!(
        same_vec(near, Vec3::new(2.5, -0.75, 0.3), 1e-15),
        "{near:?}"
    );
    let far = velocity_for_position(
        &gains,
        Vec3::new(30.0, 40.0, -10.0),
        Vec3::zero(),
        Vec3::zero(),
    );
    assert!(same_vec(far, Vec3::new(3.0, 4.0, -3.0), 1e-12), "{far:?}");
    let below = velocity_for_position(
        &gains,
        Vec3::new(0.0, 0.0, 10.0),
        Vec3::zero(),
        Vec3::zero(),
    );
    assert!(same(below.z, 1.0, 0.0), "{below:?}");
}

#[test]
fn a_mission_moves_on_within_acceptance_and_holds_the_last_point() {
    assert!(Mission::new(Vec::new()).is_none());
    let point = |north: f64| Waypoint {
        position_m: Vec3::new(north, 0.0, -5.0),
        yaw_rad: north,
        acceptance_m: 0.5,
    };
    let mut mission = Mission::new(vec![point(0.0), point(10.0)]).unwrap();
    let first = mission.setpoint(Vec3::new(3.0, 0.0, -5.0));
    assert_eq!(
        first,
        Setpoint::Position {
            position_m: point(0.0).position_m,
            yaw_rad: 0.0
        }
    );
    assert_eq!(mission.current(), 0);
    let second = mission.setpoint(Vec3::new(0.4, 0.0, -5.0));
    assert_eq!(
        second,
        Setpoint::Position {
            position_m: point(10.0).position_m,
            yaw_rad: 10.0
        }
    );
    assert!(!mission.finished());
    assert_eq!(mission.current(), 1);
    let last = mission.setpoint(Vec3::new(10.0, 0.5, -5.0));
    assert!(mission.finished());
    assert_eq!(last, second);
    assert_eq!(mission.setpoint(Vec3::zero()), second);
}

#[test]
fn every_gain_name_sets_one_gain() {
    let defaults = Gains::default();
    for (name, kind) in GAIN_NAMES {
        assert_eq!(gain_kind(name), Some(kind));
        let changed = defaults.with(name, 1234.5).unwrap();
        assert_ne!(changed, defaults, "{name}");
        let again = changed.with(name, 1234.5).unwrap();
        assert_eq!(again, changed, "{name}");
    }
    let names: std::collections::BTreeSet<_> = GAIN_NAMES.iter().map(|(name, _)| *name).collect();
    assert_eq!(names.len(), GAIN_NAMES.len());
    assert_eq!(gain_kind("roll_rate_i"), Some(GainKind::PerSecondSquared));
    assert_eq!(gain_kind("p"), None);
}

#[test]
fn gains_land_where_their_names_say() {
    let gains = Gains::default()
        .with("pitch_rate_d", 7.0)
        .and_then(|g| g.with("yaw_rate_ff", 0.5))
        .and_then(|g| g.with("rate_d_cutoff", 45.0))
        .and_then(|g| g.with("velocity_z_i", 0.25))
        .and_then(|g| g.with("max_tilt", 0.5))
        .unwrap();
    let [roll, pitch, yaw] = gains.rate;
    assert!(same(pitch.d, 7.0, 0.0) && same(yaw.ff, 0.5, 0.0));
    assert!(
        [roll, pitch, yaw]
            .iter()
            .all(|axis| same(axis.d_cutoff_hz, 45.0, 0.0))
    );
    assert!(same(gains.velocity_z.i, 0.25, 0.0) && same(gains.max_tilt_rad, 0.5, 0.0));
    assert!(same(roll.d, Gains::default().rate[0].d, 0.0));
}

#[test]
fn gains_refuse_unknown_names_and_bad_values() {
    let gains = Gains::default();
    assert_eq!(
        gains.with("roll_p", 1.0),
        Err(GainError::Unknown("roll_p".to_owned()))
    );
    assert_eq!(
        gains.with("roll_rate_x", 1.0),
        Err(GainError::Unknown("roll_rate_x".to_owned()))
    );
    assert_eq!(
        gains.with("spin_rate_p", 1.0),
        Err(GainError::Unknown("spin_rate_p".to_owned()))
    );
    assert!(matches!(
        gains.with("attitude_p", -1.0),
        Err(GainError::Value { .. })
    ));
    assert!(matches!(
        gains.with("attitude_p", f64::NAN),
        Err(GainError::Value { .. })
    ));
    assert!(matches!(
        gains.with("attitude_p", f64::INFINITY),
        Err(GainError::Value { .. })
    ));
    assert!(gains.with("attitude_p", 0.0).is_ok());
    let message = GainError::Unknown("roll_p".to_owned()).to_string();
    assert!(message.contains("roll_p"), "{message}");
}

fn vehicle() -> VehicleLimits {
    VehicleLimits {
        mass_kg: 2.0,
        inertia_kg_m2: Mat3::from_diagonal([0.02, 0.02, 0.04]),
        max_thrust_n: 40.0,
        gravity_m_s2: G_M_S2,
    }
}

fn hovering() -> RigidBodyState {
    RigidBodyState::at_rest(Vec3::new(0.0, 0.0, -10.0), Rotation::identity())
}

#[test]
fn acro_flies_the_rates_and_the_thrust_it_is_given() {
    let mut cascade = Cascade::new(Gains::default());
    let rates = Vec3::<Body>::new(0.5, -0.25, 1.0);
    let setpoint = Setpoint::Acro {
        rates_rad_s: rates,
        thrust_n: 12.0,
    };
    cascade.outer(
        &setpoint,
        &hovering(),
        &vehicle(),
        0.02,
        Feedback::default(),
    );
    cascade.attitude(&hovering());
    assert!(cascade.attitude_setpoint().is_none());
    assert_eq!(cascade.rate_setpoint(), rates);
    let wrench = cascade.rate(&hovering(), &vehicle(), DT_S, Feedback::default());
    assert!(same(wrench.thrust_n, 12.0, 0.0));
    assert!(wrench.moment_b.x > 0.0 && wrench.moment_b.y < 0.0 && wrench.moment_b.z > 0.0);
}

#[test]
fn angle_mode_levels_at_the_current_heading() {
    let mut cascade = Cascade::new(Gains::default());
    let heading = EulerAngles {
        yaw_rad: 1.0,
        pitch_rad: 0.0,
        roll_rad: 0.0,
    };
    let state = RigidBodyState::at_rest(Vec3::zero(), Rotation::from_euler(heading));
    let setpoint = Setpoint::Angle {
        roll_rad: 0.2,
        pitch_rad: -0.1,
        yaw_rate_rad_s: 0.3,
        thrust_n: 30.0,
    };
    cascade.outer(&setpoint, &state, &vehicle(), 0.02, Feedback::default());
    let wanted = cascade.attitude_setpoint().unwrap().to_euler();
    assert!(same(wanted.yaw_rad, 1.0, 1e-12) && same(wanted.roll_rad, 0.2, 1e-12));
    assert!(same(wanted.pitch_rad, -0.1, 1e-12));
    cascade.attitude(&state);
    let rates = cascade.rate_setpoint();
    assert!(
        rates.x > 0.0 && rates.y < 0.0 && rates.z > 0.29,
        "{rates:?}"
    );
    let wrench = cascade.rate(&state, &vehicle(), DT_S, Feedback::default());
    assert!(same(wrench.thrust_n, 30.0, 0.0));
}

#[test]
fn hovering_in_place_asks_for_the_weight() {
    for setpoint in [
        Setpoint::Position {
            position_m: Vec3::new(0.0, 0.0, -10.0),
            yaw_rad: 0.0,
        },
        Setpoint::Velocity {
            velocity_m_s: Vec3::zero(),
            yaw_rad: 0.0,
        },
        Setpoint::AltitudeHold {
            roll_rad: 0.0,
            pitch_rad: 0.0,
            yaw_rate_rad_s: 0.0,
            climb_m_s: 0.0,
        },
    ] {
        let mut cascade = Cascade::new(Gains::default());
        cascade.outer(
            &setpoint,
            &hovering(),
            &vehicle(),
            0.02,
            Feedback::default(),
        );
        cascade.attitude(&hovering());
        let wrench = cascade.rate(&hovering(), &vehicle(), DT_S, Feedback::default());
        assert!(
            same(wrench.thrust_n, 2.0 * G_M_S2, 1e-12),
            "{setpoint:?}: {wrench:?}"
        );
        assert!(
            same_vec(wrench.moment_b, Vec3::zero(), 1e-12),
            "{setpoint:?}"
        );
    }
}

#[test]
fn a_climb_asks_for_more_thrust_and_a_tilted_body_for_its_share() {
    let mut cascade = Cascade::new(Gains::default());
    let climb = Setpoint::Velocity {
        velocity_m_s: Vec3::new(0.0, 0.0, -1.0),
        yaw_rad: 0.0,
    };
    cascade.outer(&climb, &hovering(), &vehicle(), 0.02, Feedback::default());
    let level = cascade.rate(&hovering(), &vehicle(), DT_S, Feedback::default());
    let gains = Gains::default();
    let wanted = 2.0 * (G_M_S2 + gains.velocity_z.p * 1.0);
    assert!(same(level.thrust_n, wanted, 1e-12), "{level:?}");
    // The body tilted 60° from the thrust it wants gives it half its share along its own axis.
    let roll = EulerAngles {
        yaw_rad: 0.0,
        pitch_rad: 0.0,
        roll_rad: core::f64::consts::FRAC_PI_3,
    };
    let tilted = RigidBodyState::at_rest(Vec3::new(0.0, 0.0, -10.0), Rotation::from_euler(roll));
    let half = cascade.rate(&tilted, &vehicle(), DT_S, Feedback::default());
    assert!(same(half.thrust_n, wanted / 2.0, 1e-9), "{half:?}");
}

#[test]
fn attitude_rates_take_the_shorter_way_when_the_error_has_a_negative_scalar() {
    let half = 170.0_f64.to_radians() / 2.0;
    let left = rotation(Quat::new(libm::cos(half), 0.0, 0.0, -libm::sin(half)));
    let right = rotation(Quat::new(libm::cos(half), 0.0, 0.0, libm::sin(half)));
    // From 170° right to 170° left is 20° further right the shorter way, not 340° back left.
    let rates = attitude_rates(&attitude_gains(), right, left, 0.0);
    let wanted = 8.0 * libm::sin(10.0_f64.to_radians());
    assert!(same(rates.z, wanted, 1e-12), "{rates:?}");
}

#[test]
fn attitude_rates_correct_a_pitch_error_with_the_tilt_gain() {
    let tilt = Quat::new(libm::cos(0.04), 0.0, libm::sin(0.04), 0.0);
    let rates = attitude_rates(&attitude_gains(), Rotation::identity(), rotation(tilt), 0.0);
    let wanted = Vec3::new(0.0, 20.0 * libm::sin(0.04), 0.0);
    assert!(same_vec(rates, wanted, 1e-12), "{rates:?}");
}

#[test]
fn a_thrust_of_no_finite_length_has_no_attitude() {
    assert!(attitude_for_thrust(Vec3::new(f64::INFINITY, 0.0, -1.0), 0.0).is_none());
    assert!(attitude_for_thrust(Vec3::new(0.0, 0.0, -1.0), f64::NAN).is_none());
}

#[test]
fn the_cascade_reports_its_integrals() {
    let mut cascade = Cascade::new(Gains::default());
    let rates = Setpoint::Acro {
        rates_rad_s: Vec3::new(1.0, -2.0, 0.5),
        thrust_n: 20.0,
    };
    cascade.outer(&rates, &hovering(), &vehicle(), 0.02, Feedback::default());
    cascade.rate(&hovering(), &vehicle(), DT_S, Feedback::default());
    let [roll, pitch, yaw] = Gains::default().rate;
    let wanted = [roll.i * DT_S, -2.0 * pitch.i * DT_S, 0.5 * yaw.i * DT_S];
    let found = cascade.rate_integrals();
    assert!(
        found.iter().zip(wanted).all(|(a, b)| same(*a, b, 1e-15)),
        "{found:?}"
    );
    let climb = Setpoint::Velocity {
        velocity_m_s: Vec3::new(0.5, 0.0, -1.0),
        yaw_rad: 0.0,
    };
    cascade.outer(&climb, &hovering(), &vehicle(), 0.02, Feedback::default());
    let gains = Gains::default();
    let wanted_velocity = [
        0.5 * gains.velocity_xy.i * 0.02,
        0.0,
        -gains.velocity_z.i * 0.02,
    ];
    let found_velocity = cascade.velocity_integrals();
    assert!(
        found_velocity
            .iter()
            .zip(wanted_velocity)
            .all(|(a, b)| same(*a, b, 1e-15)),
        "{found_velocity:?}"
    );
}

fn altitude_hold(climb_m_s: f64) -> Setpoint {
    Setpoint::AltitudeHold {
        roll_rad: 0.0,
        pitch_rad: 0.0,
        yaw_rate_rad_s: 0.0,
        climb_m_s,
    }
}

#[test]
fn altitude_hold_divides_by_the_cosine_of_the_tilt() {
    let mut cascade = Cascade::new(Gains::default());
    let roll = EulerAngles {
        yaw_rad: 0.0,
        pitch_rad: 0.0,
        roll_rad: core::f64::consts::FRAC_PI_6,
    };
    let tilted = RigidBodyState::at_rest(Vec3::new(0.0, 0.0, -10.0), Rotation::from_euler(roll));
    cascade.outer(
        &altitude_hold(1.0),
        &tilted,
        &vehicle(),
        0.02,
        Feedback::default(),
    );
    let wrench = cascade.rate(&tilted, &vehicle(), DT_S, Feedback::default());
    let cos_tilt = libm::cos(core::f64::consts::FRAC_PI_6);
    let wanted = 2.0 * (G_M_S2 + Gains::default().velocity_z.p * 1.0) / cos_tilt;
    assert!(same(wrench.thrust_n, wanted, 1e-9), "{wrench:?}");
}

/// One outer-loop step of altitude hold toward `climb_m_s` from the hover; the thrust asked.
fn hold_step(cascade: &mut Cascade, climb_m_s: f64) -> f64 {
    let state = hovering();
    let feedback = Feedback::default();
    cascade.outer(
        &altitude_hold(climb_m_s),
        &state,
        &vehicle(),
        0.02,
        feedback,
    );
    cascade.rate(&state, &vehicle(), DT_S, feedback).thrust_n
}
#[test]

fn altitude_hold_keeps_the_thrust_within_limits_and_holds_its_integral_there() {
    let mut cascade = Cascade::new(Gains::default());
    let full = hold_step(&mut cascade, 100.0);
    assert!(same(full, 40.0, 0.0), "{full}");
    let [_, _, wound] = cascade.velocity_integrals();
    hold_step(&mut cascade, 100.0);
    let [_, _, held] = cascade.velocity_integrals();
    assert!(same(held, wound, 0.0), "{wound} then {held}");
    let least = hold_step(&mut Cascade::new(Gains::default()), -100.0);
    assert!(same(least, 40.0 * MIN_THRUST_FRACTION, 1e-12), "{least}");
    let mut free = Cascade::new(Gains::default());
    hold_step(&mut free, 0.5);
    let [_, _, first] = free.velocity_integrals();
    hold_step(&mut free, 0.5);
    let [_, _, second] = free.velocity_integrals();
    assert!(
        same(second, 2.0 * first, 1e-15) && first < 0.0,
        "{first} then {second}"
    );
}

#[test]
fn no_limit_or_gain_makes_a_loop_panic() {
    let broken = VehicleLimits {
        max_thrust_n: f64::NAN,
        ..vehicle()
    };
    for setpoint in [altitude_hold(1.0), hold_position()] {
        let mut cascade = Cascade::new(Gains::default());
        cascade.outer(&setpoint, &hovering(), &broken, 0.02, Feedback::default());
        cascade.attitude(&hovering());
        let wrench = cascade.rate(&hovering(), &broken, DT_S, Feedback::default());
        assert!(wrench.thrust_n >= 0.0, "{wrench:?}");
    }
    let odd = Gains {
        max_yaw_rate_rad_s: f64::NAN,
        max_climb_m_s: -1.0,
        ..Gains::default()
    };
    let mut cascade = Cascade::new(odd);
    cascade.outer(
        &hold_position(),
        &hovering(),
        &vehicle(),
        0.02,
        Feedback::default(),
    );
    cascade.attitude(&hovering());
    let mut axis = Pid::new();
    let nan_limit = PidGains {
        integral_limit: f64::NAN,
        ..pid(1.0, 1.0, 0.0)
    };
    axis.update(&nan_limit, 1.0, 0.0, DT_S, false);
}

fn hold_position() -> Setpoint {
    Setpoint::Position {
        position_m: Vec3::new(1.0, 0.0, -12.0),
        yaw_rad: 0.0,
    }
}

#[test]
fn only_a_held_place_and_a_point_on_a_path_ask_for_a_position() {
    let place = Vec3::new(3.0, -4.0, -12.0);
    let held = Setpoint::Position {
        position_m: place,
        yaw_rad: 0.2,
    };
    let on_a_path = Setpoint::Track(FlatOutput::hold(place, 0.2));
    assert_eq!(held.position_m(), Some(place));
    assert_eq!(on_a_path.position_m(), Some(place));
    let elsewhere = [
        Setpoint::Acro {
            rates_rad_s: Vec3::zero(),
            thrust_n: 1.0,
        },
        Setpoint::Angle {
            roll_rad: 0.1,
            pitch_rad: 0.1,
            yaw_rate_rad_s: 0.0,
            thrust_n: 1.0,
        },
        Setpoint::AltitudeHold {
            roll_rad: 0.1,
            pitch_rad: 0.1,
            yaw_rate_rad_s: 0.0,
            climb_m_s: 1.0,
        },
        Setpoint::Velocity {
            velocity_m_s: place,
            yaw_rad: 0.2,
        },
    ];
    for setpoint in elsewhere {
        assert_eq!(setpoint.position_m(), None, "{setpoint:?}");
    }
}
