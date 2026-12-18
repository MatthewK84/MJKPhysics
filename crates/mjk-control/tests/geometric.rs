//! The geometric controller (#27): the flat outputs against the closed form of a level turn and
//! against finite differences, the figure-eight's derivatives, the attitude error's large-angle
//! form, the tilt cap, the controller at its reference, its gains and the setpoints it flies.

use mjk_control::multirotor::{
    Cascade, Feedback, FigureEight, FlatOutput, GEOMETRIC_GAIN_NAMES, GainError, GainKind, Gains,
    Geometric, GeometricGains, Mode, Setpoint, VehicleLimits, attitude_error, axes_for,
    correction_rate, desired_attitude, flat_state, geometric_gain_kind, reference_for, tilt_capped,
    tracks,
};
use mjk_dynamics::RigidBodyState;
use mjk_math::{Body, EulerAngles, Mat3, Rotation, Vec3, World};

type Failure = Box<dyn std::error::Error>;

const G: f64 = 9.80665;

/// `amplitude · sin(ωt + φ)` and its first four derivatives.
fn harmonic(amplitude: f64, omega: f64, phase: f64, time: f64) -> [f64; 5] {
    let angle = omega * time + phase;
    let (sine, cosine) = (libm::sin(angle), libm::cos(angle));
    let first = amplitude * omega;
    let second = first * omega;
    let third = second * omega;
    let fourth = third * omega;
    [
        amplitude * sine,
        first * cosine,
        -second * sine,
        -third * cosine,
        fourth * sine,
    ]
}

/// The `k`th entry of `values`, or NaN.
fn nth(values: &[f64; 5], k: usize) -> f64 {
    values.get(k).copied().unwrap_or(f64::NAN)
}

/// A trajectory that moves on every axis and turns: three harmonics and a swinging heading.
fn wobble(t: f64) -> FlatOutput {
    let x = harmonic(1.0, 1.1, 0.2, t);
    let y = harmonic(0.6, 1.7, 0.9, t);
    let z = harmonic(0.3, 1.3, 0.4, t);
    let psi = harmonic(0.4, 0.7, 0.1, t);
    let at = |k: usize| Vec3::<World>::new(nth(&x, k), nth(&y, k), nth(&z, k));
    FlatOutput {
        position_m: at(0),
        velocity_m_s: at(1),
        acceleration_m_s2: at(2),
        jerk_m_s3: at(3),
        snap_m_s4: at(4),
        yaw_rad: 0.3 + nth(&psi, 0),
        yaw_rate_rad_s: nth(&psi, 1),
        yaw_acceleration_rad_s2: nth(&psi, 2),
    }
}

/// A level circle of radius `r` at angular rate `omega`, heading along the path.
fn circle(r: f64, omega: f64, t: f64) -> FlatOutput {
    let x = harmonic(r, omega, core::f64::consts::FRAC_PI_2, t);
    let y = harmonic(r, omega, 0.0, t);
    let at = |k: usize| Vec3::<World>::new(nth(&x, k), nth(&y, k), 0.0);
    FlatOutput {
        position_m: at(0),
        velocity_m_s: at(1),
        acceleration_m_s2: at(2),
        jerk_m_s3: at(3),
        snap_m_s4: at(4),
        yaw_rad: omega * t + core::f64::consts::FRAC_PI_2,
        yaw_rate_rad_s: omega,
        yaw_acceleration_rad_s2: 0.0,
    }
}

/// `(a⁻¹ b)`'s rotation vector, for nearby attitudes: `½ (M − Mᵀ)^∨` of its matrix.
fn small_turn(a: Rotation<World, Body>, b: Rotation<World, Body>) -> Vec3<Body> {
    let m = (a.inverse() * b).matrix();
    Vec3::new(
        0.5 * (m[2][1] - m[1][2]),
        0.5 * (m[0][2] - m[2][0]),
        0.5 * (m[1][0] - m[0][1]),
    )
}

#[test]
fn a_level_turn_tilts_by_its_closed_form_and_turns_at_its_rate() -> Result<(), Failure> {
    let (r, omega) = (4.0, 1.2);
    for t in [0.0, 0.7, 2.9] {
        let flat = flat_state(&circle(r, omega, t), G).ok_or("a flat state")?;
        let v = r * omega;
        let tilt = libm::acos(flat.axes.b3.z);
        assert!((tilt - libm::atan(v * v / (r * G))).abs() < 1e-12, "{tilt}");
        assert!((flat.specific_thrust_m_s2 - libm::hypot(G, r * omega * omega)).abs() < 1e-12);
        // The body turns about the world's vertical at the circle's rate.
        let expected = Vec3::<Body>::new(flat.axes.b1.z, flat.axes.b2.z, flat.axes.b3.z) * omega;
        assert!(
            (flat.rates_rad_s - expected).norm() < 1e-12,
            "{:?}",
            flat.rates_rad_s
        );
        assert!(flat.angular_acceleration_rad_s2.norm() < 1e-12);
        // The nose points along the path.
        let velocity = circle(r, omega, t).velocity_m_s * (1.0 / v);
        assert!((flat.axes.b1.dot(velocity) - libm::cos(0.0)).abs() < 1e-12);
    }
    Ok(())
}

#[test]
fn the_rates_and_angular_acceleration_match_finite_differences() -> Result<(), Failure> {
    let h = 1e-4;
    let path = FigureEight {
        center_m: Vec3::new(1.0, -2.0, -50.0),
        half_length_m: 5.0,
        half_width_m: 2.5,
        period_s: 8.4,
        yaw_rad: 0.4,
    };
    for t in [0.3, 1.9, 4.4, 7.1] {
        let samples: [&dyn Fn(f64) -> FlatOutput; 2] = [&wobble, &|s| path.sample(s)];
        for sample in samples {
            let [before, now, after] =
                [t - h, t, t + h].map(|s| flat_state(&sample(s), G).ok_or("a flat state"));
            let (before, now, after) = (before?, now?, after?);
            let rotation = |state: &mjk_control::multirotor::FlatState| state.axes.rotation();
            let turned = small_turn(
                rotation(&before).ok_or("an attitude")?,
                rotation(&after).ok_or("an attitude")?,
            ) * (0.5 / h);
            assert!(
                (turned - now.rates_rad_s).norm() < 1e-6,
                "{turned:?} {now:?}"
            );
            let accelerated = (after.rates_rad_s - before.rates_rad_s) * (0.5 / h);
            assert!(
                (accelerated - now.angular_acceleration_rad_s2).norm() < 1e-6,
                "{accelerated:?} {now:?}"
            );
        }
    }
    Ok(())
}

#[test]
fn free_fall_and_a_thrust_along_the_heading_have_no_flat_state() {
    let fall = FlatOutput {
        acceleration_m_s2: Vec3::new(0.0, 0.0, G),
        ..FlatOutput::hold(Vec3::zero(), 0.0)
    };
    assert!(flat_state(&fall, G).is_none());
    let along = FlatOutput {
        acceleration_m_s2: Vec3::new(-1e11, 0.0, G - 0.1),
        ..FlatOutput::hold(Vec3::zero(), 0.0)
    };
    assert!(flat_state(&along, G).is_none());
    let exactly = FlatOutput {
        acceleration_m_s2: Vec3::new(-5.0, 0.0, G),
        ..FlatOutput::hold(Vec3::zero(), 0.0)
    };
    assert!(flat_state(&exactly, G).is_none());
    let unbounded = FlatOutput {
        jerk_m_s3: Vec3::new(f64::INFINITY, 0.0, 0.0),
        ..FlatOutput::hold(Vec3::zero(), 0.0)
    };
    assert!(flat_state(&unbounded, G).is_none());
    // Finite rates with an infinite angular acceleration are refused too.
    let jolted = FlatOutput {
        snap_m_s4: Vec3::new(f64::INFINITY, 0.0, 0.0),
        ..FlatOutput::hold(Vec3::zero(), 0.0)
    };
    assert!(flat_state(&jolted, G).is_none());
    // A specific thrust exactly at the floor is free fall.
    assert!(flat_state(&FlatOutput::hold(Vec3::zero(), 0.0), 1e-9).is_none());
    assert!(flat_state(&FlatOutput::hold(Vec3::zero(), 0.0), 2e-9).is_some());
    let hover = flat_state(&FlatOutput::hold(Vec3::zero(), 0.0), G);
    assert!(hover.is_some_and(|state| state.rates_rad_s.norm() == 0.0));
}

#[test]
fn the_axes_keep_the_nose_in_the_headings_plane() -> Result<(), Failure> {
    let b3 = Vec3::<World>::new(0.3, -0.2, 0.9)
        .normalized()
        .ok_or("a unit")?;
    let axes = axes_for(b3, 0.8).ok_or("axes")?;
    assert!(axes.b2.dot(axes.heading).abs() < 1e-15);
    assert!((axes.b1.cross(axes.b2) - axes.b3).norm() < 1e-15);
    assert!((axes.heading_right - Vec3::new(-libm::sin(0.8), libm::cos(0.8), 0.0)).norm() < 1e-15);
    let rotation = axes.rotation().ok_or("a rotation")?;
    assert!((rotation.rotate(Vec3::<Body>::new(0.0, 0.0, 1.0)) - b3).norm() < 1e-15);
    assert!(axes_for(Vec3::new(1.0, 0.0, 0.0), 0.0).is_none());
    Ok(())
}

#[test]
fn each_figure_eight_derivative_is_the_rate_of_the_one_before() {
    let path = FigureEight {
        center_m: Vec3::new(0.0, 0.0, -50.0),
        half_length_m: 5.0,
        half_width_m: 2.5,
        period_s: 8.4,
        yaw_rad: 0.2,
    };
    let h = 1e-5;
    for t in [0.0, 1.3, 5.0] {
        let (before, now, after) = (path.sample(t - h), path.sample(t), path.sample(t + h));
        let pairs = [
            (before.position_m, after.position_m, now.velocity_m_s),
            (
                before.velocity_m_s,
                after.velocity_m_s,
                now.acceleration_m_s2,
            ),
            (
                before.acceleration_m_s2,
                after.acceleration_m_s2,
                now.jerk_m_s3,
            ),
            (before.jerk_m_s3, after.jerk_m_s3, now.snap_m_s4),
        ];
        for (low, high, derivative) in pairs {
            assert!(((high - low) * (0.5 / h) - derivative).norm() < 1e-6);
        }
        assert!((now.yaw_rad - 0.2).abs() < 1e-300);
    }
    let start = path.sample(0.0);
    assert!((start.position_m - path.center_m).norm() < 1e-300);
    let omega = core::f64::consts::TAU / 8.4;
    assert!((start.velocity_m_s - Vec3::new(5.0 * omega, 5.0 * omega, 0.0)).norm() < 1e-12);
}

#[test]
fn the_attitude_error_grows_as_twice_the_sine_of_half_the_angle() -> Result<(), Failure> {
    let axis = Vec3::<Body>::new(0.2, -0.6, 0.3)
        .normalized()
        .ok_or("a unit")?;
    let setpoint = Rotation::<World, Body>::from_euler(EulerAngles {
        yaw_rad: 0.4,
        pitch_rad: -0.2,
        roll_rad: 0.1,
    });
    for angle in [1e-3, 0.3, 1.6, 2.5, 3.1] {
        let error = attitude_error(setpoint.plus(axis * angle), setpoint);
        let expected = axis * (2.0 * libm::sin(0.5 * angle));
        assert!((error - expected).norm() < 1e-9, "{angle}: {error:?}");
    }
    let half_turn = setpoint.plus(axis * core::f64::consts::PI);
    assert!(attitude_error(half_turn, setpoint).norm() < 1e-6);
    assert!(attitude_error(setpoint, setpoint).norm() < 1e-15);
    Ok(())
}

#[test]
fn the_commanded_tilt_is_capped_and_a_downward_thrust_is_level() {
    let limit = 35.0_f64.to_radians();
    let capped = tilt_capped(Vec3::new(30.0, 40.0, 9.8), limit);
    let horizontal = libm::hypot(capped.x, capped.y);
    assert!((horizontal - 9.8 * libm::tan(limit)).abs() < 1e-12);
    assert!((capped.x / capped.y - 0.75).abs() < 1e-12);
    assert!((capped.z - 9.8).abs() < 1e-300);
    let within = Vec3::new(1.0, -2.0, 9.8);
    assert_eq!(tilt_capped(within, limit), within);
    assert_eq!(
        tilt_capped(Vec3::new(3.0, 0.0, -1.0), limit),
        Vec3::new(0.0, 0.0, 1.0)
    );
    assert_eq!(
        tilt_capped(Vec3::new(3.0, 0.0, 0.0), limit),
        Vec3::new(0.0, 0.0, 1.0)
    );
    let flat = tilt_capped(Vec3::new(3.0, 0.0, 1.0), 2.0);
    assert!(
        (flat.x - 3.0).abs() < 1e-300,
        "a cap past a quarter turn caps nothing"
    );
    let upright = tilt_capped(Vec3::new(3.0, 0.0, 1.0), -0.5);
    assert!(upright.x.abs() < 1e-300, "a negative cap is none");
}

#[test]
fn the_desired_attitude_points_body_z_along_the_wanted_thrust() -> Result<(), Failure> {
    let wanted = Vec3::<World>::new(2.0, -1.0, 9.0);
    let attitude = desired_attitude(wanted, 0.5).ok_or("an attitude")?;
    let down = attitude.rotate(Vec3::<Body>::new(0.0, 0.0, 1.0));
    assert!((down - wanted * (1.0 / wanted.norm())).norm() < 1e-15);
    assert!(desired_attitude(Vec3::new(0.0, 0.0, 1e-6), 0.0).is_none());
    assert!(desired_attitude(Vec3::new(0.0, 0.0, 2e-6), 0.0).is_some());
    assert!(desired_attitude(Vec3::new(f64::NAN, 0.0, 9.0), 0.0).is_none());
    Ok(())
}

fn limits() -> VehicleLimits {
    VehicleLimits {
        mass_kg: 1.2,
        inertia_kg_m2: Mat3::from_diagonal([0.011, 0.013, 0.021]),
        max_thrust_n: 60.0,
        gravity_m_s2: G,
    }
}

#[test]
fn on_its_reference_it_asks_for_the_flat_thrust_and_moment() -> Result<(), Failure> {
    let limits = limits();
    for reference in [circle(3.0, 1.1, 0.8), wobble(1.4)] {
        let flat = flat_state(&reference, G).ok_or("a flat state")?;
        let state = RigidBodyState {
            position_m: reference.position_m,
            velocity_m_s: reference.velocity_m_s,
            q_wb: flat.axes.rotation().ok_or("an attitude")?,
            omega_rad_s: flat.rates_rad_s,
        };
        let mut controller = Geometric::new(GeometricGains::default());
        let wrench = controller.update(&reference, &state, &limits);
        assert!((wrench.thrust_n - limits.mass_kg * flat.specific_thrust_m_s2).abs() < 1e-12);
        let inertia = limits.inertia_kg_m2;
        let omega = flat.rates_rad_s;
        let moment = inertia * flat.angular_acceleration_rad_s2 + omega.cross(inertia * omega);
        assert!((wrench.moment_b - moment).norm() < 1e-12, "{wrench:?}");
        let setpoint = controller.attitude_setpoint().ok_or("a setpoint")?;
        assert!(attitude_error(state.q_wb, setpoint).norm() < 1e-12);
        // Spinning off the reference's rates: Lee's `−k_Ω e_Ω − ω × ω_d` terms, Eq. (MRC-17).
        let slip = Vec3::<Body>::new(0.1, -0.2, 0.3);
        let spun = RigidBodyState {
            omega_rad_s: omega + slip,
            ..state
        };
        let spun_wrench = controller.update(&reference, &spun, &limits);
        let w = spun.omega_rad_s;
        let alpha = slip * (-GeometricGains::default().rate_k) - w.cross(omega)
            + flat.angular_acceleration_rad_s2;
        let spun_moment = inertia * alpha + w.cross(inertia * w);
        assert!(
            (spun_wrench.moment_b - spun_moment).norm() < 1e-12,
            "{spun_wrench:?}"
        );
    }
    Ok(())
}

fn hover_reference() -> FlatOutput {
    FlatOutput::hold(Vec3::new(0.0, 0.0, -10.0), 0.0)
}

fn level() -> RigidBodyState {
    RigidBodyState::at_rest(hover_reference().position_m, Rotation::identity())
}

#[test]
fn it_corrects_position_and_velocity_errors() {
    let limits = limits();
    let gains = GeometricGains::default();
    let mut controller = Geometric::new(gains);
    let below = RigidBodyState {
        position_m: Vec3::new(0.0, 0.0, -9.0),
        velocity_m_s: Vec3::new(0.0, 0.0, 0.5),
        ..level()
    };
    let wrench = controller.update(&hover_reference(), &below, &limits);
    let climb = G + gains.position_k + 0.5 * gains.velocity_k;
    assert!(
        (wrench.thrust_n - limits.mass_kg * climb).abs() < 1e-12,
        "{wrench:?}"
    );
    let starved = VehicleLimits {
        max_thrust_n: 1.0,
        ..limits
    };
    let held = controller.update(&hover_reference(), &level(), &starved);
    assert!((held.thrust_n - 1.0).abs() < 1e-300);
}

#[test]
fn it_corrects_attitude_and_rate_errors() {
    let limits = limits();
    let gains = GeometricGains::default();
    let mut controller = Geometric::new(gains);
    let rolled = RigidBodyState {
        q_wb: Rotation::from_euler(EulerAngles {
            yaw_rad: 0.0,
            pitch_rad: 0.0,
            roll_rad: 0.2,
        }),
        omega_rad_s: Vec3::new(0.3, 0.0, 0.0),
        ..level()
    };
    let wrench = controller.update(&hover_reference(), &rolled, &limits);
    let expected_alpha = -gains.attitude_k * 2.0 * libm::sin(0.1) - gains.rate_k * 0.3;
    let inertia = limits.inertia_kg_m2.diagonal();
    assert!(
        (wrench.moment_b.x - inertia[0] * expected_alpha).abs() < 1e-12,
        "{wrench:?}"
    );
    assert!((wrench.thrust_n - limits.mass_kg * G * libm::cos(0.2)).abs() < 1e-12);
}

#[test]
fn upside_down_or_lost_it_asks_for_no_thrust() {
    let limits = limits();
    let mut controller = Geometric::new(GeometricGains::default());
    let inverted = RigidBodyState {
        q_wb: Rotation::from_euler(EulerAngles {
            yaw_rad: 0.0,
            pitch_rad: 0.0,
            roll_rad: 3.0,
        }),
        ..level()
    };
    let upside_down = controller.update(&hover_reference(), &inverted, &limits);
    assert!(upside_down.thrust_n.abs() < 1e-300);
    let lost = RigidBodyState {
        position_m: Vec3::new(f64::NAN, 0.0, 0.0),
        ..level()
    };
    let kept = controller.attitude_setpoint();
    let wrench = controller.update(&hover_reference(), &lost, &limits);
    assert!(
        wrench.thrust_n.abs() < 1e-300,
        "a lost state asks for no thrust"
    );
    assert_eq!(
        controller.attitude_setpoint(),
        kept,
        "and keeps its attitude setpoint"
    );
}

#[test]
fn every_geometric_gain_name_sets_one_gain_and_bad_ones_are_refused() {
    let defaults = GeometricGains::default();
    assert_eq!(GEOMETRIC_GAIN_NAMES.len(), 6);
    for (name, kind) in GEOMETRIC_GAIN_NAMES {
        assert_eq!(geometric_gain_kind(name), Some(kind));
        let set = defaults.with(name, 0.123);
        assert!(set.is_ok_and(|gains| gains != defaults), "{name}");
    }
    let set = |name: &str| defaults.with(name, 0.5);
    assert!(set("position_k").is_ok_and(|g| (g.position_k - 0.5).abs() < 1e-300));
    assert!(set("velocity_k").is_ok_and(|g| (g.velocity_k - 0.5).abs() < 1e-300));
    assert!(set("attitude_k").is_ok_and(|g| (g.attitude_k - 0.5).abs() < 1e-300));
    assert!(set("rate_k").is_ok_and(|g| (g.rate_k - 0.5).abs() < 1e-300));
    assert!(set("max_tilt").is_ok_and(|g| (g.max_tilt_rad - 0.5).abs() < 1e-300));
    assert!(set("max_rate").is_ok_and(|g| (g.max_rate_rad_s - 0.5).abs() < 1e-300));
    assert_eq!(geometric_gain_kind("max_rate"), Some(GainKind::AngularRate));
    assert_eq!(geometric_gain_kind("max_tilt"), Some(GainKind::Angle));
    assert_eq!(geometric_gain_kind("attitude_p"), None);
    assert_eq!(
        set("attitude_p"),
        Err(GainError::Unknown("attitude_p".to_owned()))
    );
    assert!(matches!(
        defaults.with("rate_k", -1.0),
        Err(GainError::Value { .. })
    ));
    assert!(matches!(
        defaults.with("rate_k", f64::NAN),
        Err(GainError::Value { .. })
    ));
    assert!(defaults.with("rate_k", 0.0).is_ok());
    let message = GainError::Unknown("k".to_owned()).to_string();
    assert!(
        message.contains("`k` is not a gain of this controller"),
        "{message}"
    );
    assert_eq!(Geometric::new(defaults).gains(), &defaults);
}

#[test]
fn it_tracks_positions_velocities_and_trajectories_not_the_pilots_modes() {
    let state = RigidBodyState::at_rest(Vec3::new(1.0, 2.0, -3.0), Rotation::identity());
    let at = Vec3::new(4.0, 5.0, -6.0);
    let position = Setpoint::Position {
        position_m: at,
        yaw_rad: 0.2,
    };
    assert_eq!(
        reference_for(&position, &state),
        Some(FlatOutput::hold(at, 0.2))
    );
    let velocity = Setpoint::Velocity {
        velocity_m_s: Vec3::new(1.0, 0.0, 0.0),
        yaw_rad: 0.3,
    };
    let flown = reference_for(&velocity, &state);
    assert_eq!(
        flown,
        Some(FlatOutput {
            velocity_m_s: Vec3::new(1.0, 0.0, 0.0),
            ..FlatOutput::hold(state.position_m, 0.3)
        })
    );
    let track = Setpoint::Track(wobble(0.5));
    assert_eq!(reference_for(&track, &state), Some(wobble(0.5)));
    let pilot = [
        Setpoint::Acro {
            rates_rad_s: Vec3::zero(),
            thrust_n: 1.0,
        },
        Setpoint::Angle {
            roll_rad: 0.0,
            pitch_rad: 0.0,
            yaw_rate_rad_s: 0.0,
            thrust_n: 1.0,
        },
        Setpoint::AltitudeHold {
            roll_rad: 0.0,
            pitch_rad: 0.0,
            yaw_rate_rad_s: 0.0,
            climb_m_s: 0.0,
        },
    ];
    for setpoint in pilot {
        assert!(!tracks(&setpoint));
        assert_eq!(reference_for(&setpoint, &state), None);
    }
    for setpoint in [position, velocity, track] {
        assert!(tracks(&setpoint));
    }
}

#[test]
fn a_track_mode_samples_its_path_from_its_start() {
    let path = FigureEight {
        center_m: Vec3::new(0.0, 0.0, -50.0),
        half_length_m: 5.0,
        half_width_m: 2.5,
        period_s: 8.4,
        yaw_rad: 0.0,
    };
    let mut mode = Mode::Track { path, start_s: 2.0 };
    assert_eq!(
        mode.setpoint(Vec3::zero(), 1.0),
        Setpoint::Track(path.sample(0.0))
    );
    assert_eq!(
        mode.setpoint(Vec3::zero(), 3.5),
        Setpoint::Track(path.sample(1.5))
    );
}

#[test]
fn the_cascade_feeds_a_tracks_acceleration_forward() -> Result<(), Failure> {
    let reference = FlatOutput {
        velocity_m_s: Vec3::new(1.0, 0.0, 0.0),
        acceleration_m_s2: Vec3::new(2.0, 0.0, 0.0),
        ..FlatOutput::hold(Vec3::new(0.0, 0.0, -10.0), 0.0)
    };
    let state = RigidBodyState {
        velocity_m_s: reference.velocity_m_s,
        ..RigidBodyState::at_rest(reference.position_m, Rotation::identity())
    };
    let mut cascade = Cascade::new(Gains::default());
    cascade.outer(
        &Setpoint::Track(reference),
        &state,
        &limits(),
        0.02,
        Feedback::default(),
    );
    let attitude = cascade.attitude_setpoint().ok_or("an attitude")?.to_euler();
    assert!(
        (attitude.pitch_rad + libm::atan(2.0 / G)).abs() < 1e-12,
        "{attitude:?}"
    );
    assert!(attitude.roll_rad.abs() < 1e-12);
    assert!(
        cascade
            .velocity_integrals()
            .iter()
            .all(|value| value.abs() < 1e-300)
    );
    Ok(())
}

#[test]
fn the_rate_the_attitude_error_asks_for_is_capped() {
    let error = Vec3::<Body>::new(0.3, -0.4, 0.0);
    let free = correction_rate(error, 150.0, 30.0, 4.0);
    assert!(
        (free - Vec3::new(-1.5, 2.0, 0.0)).norm() < 1e-12,
        "{free:?}"
    );
    let capped = correction_rate(error, 150.0, 30.0, 2.0);
    assert!(
        (capped - Vec3::new(-1.2, 1.6, 0.0)).norm() < 1e-12,
        "{capped:?}"
    );
    assert_eq!(correction_rate(error, 150.0, 30.0, -1.0), Vec3::zero());
    assert_eq!(correction_rate(error, 150.0, 0.0, 4.0), Vec3::zero());
    assert_eq!(correction_rate(error, 150.0, f64::NAN, 4.0), Vec3::zero());
    let at_cap = correction_rate(Vec3::new(0.8, 0.0, 0.0), 150.0, 30.0, 4.0);
    assert!((at_cap.x + 4.0).abs() < 1e-12, "exactly at the cap is kept");
}

#[test]
fn a_large_attitude_error_spins_the_vehicle_no_faster_than_the_cap() {
    let limits = limits();
    let gains = GeometricGains::default();
    let reference = FlatOutput::hold(Vec3::new(0.0, 0.0, -10.0), 0.0);
    let spinning = RigidBodyState {
        q_wb: Rotation::from_euler(EulerAngles {
            yaw_rad: 0.0,
            pitch_rad: 0.0,
            roll_rad: 2.0,
        }),
        omega_rad_s: Vec3::new(-gains.max_rate_rad_s, 0.0, 0.0),
        ..RigidBodyState::at_rest(reference.position_m, Rotation::identity())
    };
    let mut controller = Geometric::new(gains);
    let wrench = controller.update(&reference, &spinning, &limits);
    assert!(
        wrench.moment_b.norm() < 1e-12,
        "at the cap it asks for no more: {wrench:?}"
    );
    let faster = RigidBodyState {
        omega_rad_s: Vec3::new(-2.0 * gains.max_rate_rad_s, 0.0, 0.0),
        ..spinning
    };
    let braking = controller.update(&reference, &faster, &limits);
    assert!(braking.moment_b.x > 0.0, "past it, it brakes: {braking:?}");
}
