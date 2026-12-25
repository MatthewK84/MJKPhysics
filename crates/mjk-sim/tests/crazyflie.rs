//! The Bitcraze Crazyflie 2.x (#29): the airframe file reproduces Förster's published fits
//! within their reported error, its gains are the firmware's converted, its rotors are laid out
//! as Bitcraze's, its page and the validation page quote what the file gives, and its scenario
//! passes.

use core::f64::consts::{FRAC_1_SQRT_2, PI};

use mjk_aero::propulsion::{LagMotor, MotorModel};
use mjk_control::allocation::Wrench;
use mjk_dynamics::DEFAULT_PHYSICS_HZ;
use mjk_env::G0_M_S2;
use mjk_math::Vec3;
use mjk_sim::allocator::Allocator;
use mjk_sim::config::{
    Airframe, LoadedAirframe, Spin, airframe_page, drive_train, load_airframe, load_scenario,
};
use mjk_sim::scenario::fly;

const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
const PAGE: &str = include_str!("../../../docs/src/airframes/crazyflie-2.md");
const VALIDATION: &str = include_str!("../../../docs/src/validation/crazyflie.md");
const HOVER: &str = include_str!("../../../scenarios/crazyflie-hover.toml");

/// The motor command at full duty.
const FULL_COMMAND: f64 = 65_535.0;

/// The commands of Förster's sweeps above his dead band: 2000 to 64 000 in steps of 2000.
const SWEEP: core::ops::RangeInclusive<u32> = 1..=32;

/// The two series of eq. 3.4: slope, rad/s per command; offset, rad/s; and the norm of the
/// residuals he reports, rad/s.
const SPEED_FITS: [(f64, f64, f64); 2] = [
    (0.039_502_36, 420.942_0, 599.618_7),
    (0.040_765_21, 380.835_9, 471.071_4),
];

/// The slope of eq. 3.5, N·m of torque per N of thrust.
const TORQUE_PER_THRUST: f64 = 0.005_964_552;

/// Bitcraze's thrust stand, 2015: PWM, %; the four rotors' thrust, g; mean speed, rpm.
const BITCRAZE_2015: [(f64, f64, f64); 15] = [
    (6.25, 1.6, 4485.0),
    (12.5, 4.8, 7570.0),
    (18.75, 7.9, 9374.0),
    (25.0, 10.9, 10_885.0),
    (31.25, 13.9, 12_277.0),
    (37.5, 17.3, 13_522.0),
    (43.25, 21.0, 14_691.0),
    (50.0, 24.4, 15_924.0),
    (56.25, 28.6, 17_174.0),
    (62.5, 32.8, 18_179.0),
    (68.75, 37.3, 19_397.0),
    (75.0, 41.7, 20_539.0),
    (81.25, 46.0, 21_692.0),
    (87.5, 51.9, 22_598.0),
    (93.75, 57.9, 23_882.0),
];

type Failure = Box<dyn std::error::Error>;

fn loaded() -> Result<LoadedAirframe, Failure> {
    Ok(load_airframe("airframes/crazyflie-2.toml", CRAZYFLIE)?)
}

/// One motor's thrust at `command`, N, Förster's eq. 3.3.
fn forster_thrust_n(command: f64) -> f64 {
    2.130_295e-11 * command * command + 1.032_633e-6 * command + 5.484_560e-4
}

/// The first rotor's motor, as the simulator builds it.
fn motor(airframe: &Airframe) -> Result<LagMotor, Failure> {
    let rotor = airframe.rotors.first().ok_or("a rotor")?;
    let train = drive_train(airframe, rotor, DEFAULT_PHYSICS_HZ)
        .map_err(|error| error.to_string())?
        .ok_or("a motor")?;
    match train.motor {
        MotorModel::Lag(motor) => Ok(motor),
        MotorModel::Dc(_) => Err("a lag-tier motor".into()),
    }
}

/// The propeller's tier 0 coefficients, `(k_T, k_Q)`.
fn coefficients(airframe: &Airframe) -> Result<(f64, f64), Failure> {
    let propeller = airframe.propellers.get("45mm").ok_or("the propeller")?;
    let given = propeller.model.coefficients.ok_or("coefficients")?;
    Ok((given.thrust_n_s2(), given.torque_n_m_s2()))
}

/// One rotor's steady thrust at `duty`, N, and its speed, rad/s.
fn steady(airframe: &Airframe, duty: f64) -> Result<(f64, f64), Failure> {
    let speed = motor(airframe)?.speed_map().speed_rad_s(duty);
    let (k_t, _) = coefficients(airframe)?;
    Ok((k_t * speed * speed, speed))
}

/// A gain the file sets, SI.
fn gain(airframe: &Airframe, name: &str) -> Result<f64, Failure> {
    let controller = airframe.controller.as_ref().ok_or("a controller")?;
    assert_eq!(controller.kind, "cascaded-pid");
    let value = controller.gains.get(name).ok_or(name)?;
    Ok(*value)
}

/// The duty cycle one rotor holds in hover, by the allocator the flight uses.
fn hover_duty(airframe: &Airframe) -> Result<f64, Failure> {
    let request = Wrench {
        thrust_n: airframe.mass.mass_kg() * G0_M_S2,
        moment_b: Vec3::zero(),
    };
    let commands = Allocator::from_airframe(airframe)?.commands(request, 3.7)?;
    let duty = commands.duty.first().copied().ok_or("a rotor")?;
    Ok(duty)
}

#[test]
fn the_published_page_matches_the_file() -> Result<(), Failure> {
    assert_eq!(airframe_page(&loaded()?), PAGE);
    Ok(())
}

#[test]
fn every_parameter_has_a_source() -> Result<(), Failure> {
    let loaded = loaded()?;
    assert_eq!(loaded.warnings, vec![]);
    for record in &loaded.parameters {
        assert!(record.source.is_some(), "{}", record.path);
    }
    Ok(())
}

#[test]
fn the_static_thrust_map_reproduces_forsters() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    for percent in 2_u32..=100 {
        let duty = f64::from(percent) / 100.0;
        let expected = forster_thrust_n(duty * FULL_COMMAND);
        let (thrust, _) = steady(&airframe, duty)?;
        let gap = (thrust - expected).abs();
        assert!(gap < 5e-4, "{percent} %: {gap} N");
        if percent >= 30 {
            assert!(gap < 0.0025 * expected, "{percent} %: {gap} N");
        }
    }
    let propeller = airframe.propellers.get("45mm").ok_or("the propeller")?;
    assert!(
        (propeller.max_thrust_n.expect("a thrust") - forster_thrust_n(FULL_COMMAND)).abs() < 5e-5
    );
    Ok(())
}

#[test]
fn the_speeds_are_within_the_reported_error_of_forsters_fits() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    for (slope, offset, reported) in SPEED_FITS {
        let mut squares = 0.0;
        for step in SWEEP {
            let command = 2000.0 * f64::from(step);
            let (_, speed) = steady(&airframe, command / FULL_COMMAND)?;
            let gap = speed - (slope * command + offset);
            squares += gap * gap;
        }
        let norm = libm::sqrt(squares);
        assert!(norm < reported, "{norm} against {reported} rad/s");
        let row = format!("| {reported:.1} rad/s | {norm:.1} rad/s |");
        assert!(VALIDATION.contains(&row), "{row}");
    }
    Ok(())
}

#[test]
fn the_torque_follows_forsters_slope_and_the_lag_his_transfer_function() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    let (k_t, k_q) = coefficients(&airframe)?;
    assert!((k_q / k_t / TORQUE_PER_THRUST - 1.0).abs() < 1e-4);
    // Eq. 3.16's pole, 0.9695404 a step of 2 ms.
    let expected_s = -0.002 / libm::log(0.969_540_4);
    assert!((motor(&airframe)?.time_constant_s() - expected_s).abs() < 5e-5);
    Ok(())
}

#[test]
fn the_hover_command_is_forsters() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    let command = hover_duty(&airframe)? * FULL_COMMAND;
    let share = airframe.mass.mass_kg() * G0_M_S2 / 4.0;
    let (a, b, c) = (2.130_295e-11, 1.032_633e-6, 5.484_560e-4 - share);
    let expected = (libm::sqrt(b * b - 4.0 * a * c) - b) / (2.0 * a);
    assert!(
        (command - expected).abs() < 20.0,
        "{command} against {expected}"
    );
    let row = format!("| Hover command | {expected:.0} | {command:.0} |");
    assert!(VALIDATION.contains(&row), "{row}");
    Ok(())
}

#[test]
fn the_page_compares_the_thrust_and_speed_with_bitcrazes_table() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    for (pwm, grams, rpm) in BITCRAZE_2015 {
        let (thrust, speed) = steady(&airframe, pwm / 100.0)?;
        let ours_g = 4.0 * thrust / G0_M_S2 * 1000.0;
        let ours_rpm = speed * 30.0 / PI;
        let row = format!("| {pwm} % | {grams:.1} g | {ours_g:.1} g | {rpm} | {ours_rpm:.0} |");
        assert!(VALIDATION.contains(&row), "{row}");
        if pwm >= 50.0 {
            assert!((ours_g / grams - 1.0).abs() < 0.05, "{row}");
        }
    }
    Ok(())
}

#[test]
fn the_rotors_are_bitcrazes_m1_to_m4() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    // Forward, right and spin, clockwise from the front right.
    let layout = [
        (1.0, 1.0, Spin::Ccw),
        (-1.0, 1.0, Spin::Cw),
        (-1.0, -1.0, Spin::Ccw),
        (1.0, -1.0, Spin::Cw),
    ];
    assert_eq!(airframe.rotors.len(), layout.len());
    for (rotor, (forward, right, spin)) in airframe.rotors.iter().zip(layout) {
        let arm = 0.046 * FRAC_1_SQRT_2;
        let expected = Vec3::new(forward * arm, right * arm, 0.0);
        assert!((rotor.position_m - expected).norm() < 1e-6, "{rotor:?}");
        assert_eq!(rotor.spin, spin, "{}", rotor.name);
    }
    Ok(())
}

/// True if `value` is `exact` rounded to four significant figures.
fn rounded(value: f64, exact: f64) -> bool {
    (value - exact).abs() <= 5e-4 * exact.abs()
}

#[test]
fn the_rate_gains_are_the_firmwares_converted() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    // Newtons per command unit: 0.12 N at full command.
    let newtons = 0.12 / FULL_COMMAND;
    let roll_pitch = 2.0 * 0.046 * FRAC_1_SQRT_2 * newtons;
    let yaw = 4.0 * TORQUE_PER_THRUST * newtons;
    // Axis; moment per command unit, N·m; moment of inertia, kg·m²; the firmware's P, I and D.
    let axes = [
        ("roll", roll_pitch, 16.655_602e-6, [250.0, 500.0, 2.5]),
        ("pitch", roll_pitch, 16.571_710e-6, [250.0, 500.0, 2.5]),
        ("yaw", yaw, 29.261_652e-6, [120.0, 16.7, 0.0]),
    ];
    for (axis, moment, inertia, firmware) in axes {
        for (term, value) in ["p", "i", "d"].into_iter().zip(firmware) {
            let name = format!("{axis}_rate_{term}");
            let exact = value * moment / inertia * 180.0 / PI;
            let ours = gain(&airframe, &name)?;
            assert!(rounded(ours, exact), "{name}: {ours} against {exact}");
        }
    }
    Ok(())
}

#[test]
fn the_outer_gains_and_limits_are_the_firmwares_converted() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    // Degrees of tilt to horizontal acceleration, and thousands of command units to climb.
    let tilt = G0_M_S2 * PI / 180.0;
    let climb = 4.0 * 1000.0 * 0.12 / FULL_COMMAND / airframe.mass.mass_kg();
    let expected = [
        ("attitude_p", 6.0),
        ("yaw_p", 6.0),
        ("velocity_p", 25.0 * tilt),
        ("velocity_i", tilt),
        ("velocity_d", 0.0),
        ("velocity_z_p", 25.0 * climb),
        ("velocity_z_i", 15.0 * climb),
        ("velocity_z_d", 0.0),
        ("position_p", 2.0),
        ("position_z_p", 2.0),
        ("max_tilt", 20.0 * PI / 180.0),
        ("max_speed", 1.1),
        ("max_climb", 1.1),
        ("max_descent", 1.1),
    ];
    for (name, exact) in expected {
        let ours = gain(&airframe, name)?;
        assert!(rounded(ours, exact), "{name}: {ours} against {exact}");
    }
    Ok(())
}

#[test]
fn the_hover_scenario_passes() -> Result<(), Failure> {
    let scenario = load_scenario("scenarios/crazyflie-hover.toml", HOVER)?;
    assert_eq!(scenario.airframe, "../airframes/crazyflie-2.toml");
    let flown = fly(&scenario, &loaded()?.airframe).map_err(|error| error.to_string())?;
    assert_eq!(flown.verdicts.len(), 5);
    for verdict in &flown.verdicts {
        assert!(verdict.passed(), "{verdict}");
    }
    Ok(())
}
