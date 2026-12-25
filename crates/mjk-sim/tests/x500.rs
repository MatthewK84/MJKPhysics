//! The Holybro X500 V2 (#30): the airframe file reproduces Holybro's bench test of its motor and
//! propeller, hovers as Holybro says it does, and flies PX4's gains, laid out as PX4's motors;
//! its hover is compared with the Gazebo model's motor constant; its page and the validation page
//! quote what the file gives; and its scenario passes.

use core::f64::consts::{FRAC_1_SQRT_2, PI};

use mjk_aero::propulsion::{
    Braking, DcMotor, Drive, DriveInput, MotorModel, OcvTable, OperatingPoint,
};
use mjk_aero::rotor::{RelativeWind, RotorTier};
use mjk_control::allocation::Wrench;
use mjk_control::multirotor::{Mode, Setpoint};
use mjk_dynamics::DEFAULT_PHYSICS_HZ;
use mjk_env::G0_M_S2;
use mjk_math::Vec3;
use mjk_sim::allocator::{Allocator, Commands};
use mjk_sim::config::{
    Airframe, LoadedAirframe, Spin, airframe_page, drive_train, load_airframe, load_scenario,
    rotor_model, sea_level,
};
use mjk_sim::scenario::fly;
use mjk_sim::validation::flight_control::{Response, hovering, record};

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const PAGE: &str = include_str!("../../../docs/src/airframes/holybro-x500-v2.md");
const VALIDATION: &str = include_str!("../../../docs/src/validation/x500.md");
const HOVER: &str = include_str!("../../../scenarios/x500-hover.toml");

/// Ten steps from a trimmed hover, on the rotor model the airframe names.
const TIER_3: &str = r#"
schema_version = 1
kind = "scenario"
name = "x500-tier-3"
airframe = "../airframes/holybro-x500-v2.toml"
duration_s = 0.01
start_m = [0.0, 0.0, -5.0]
cruise_m_s = 1.0
mission = []

[[assertions]]
position = { at_m = [0.0, 0.0, -5.0], max_m = 1e-5 }

[[assertions]]
tilt = { max_deg = 1e-3 }
"#;

/// The bench test's supply, V.
const BENCH_V: f64 = 16.0;

/// One row of Holybro's bench test, as printed.
#[derive(Clone, Copy, Debug)]
struct Row {
    throttle_percent: f64,
    thrust_g: f64,
    torque_n_m: f64,
    current_a: f64,
    rpm: f64,
}

const fn row(throttle_percent: f64, thrust_g: f64, torque_n_m: f64, amps: f64, rpm: f64) -> Row {
    Row {
        throttle_percent,
        thrust_g,
        torque_n_m,
        current_a: amps,
        rpm,
    }
}

/// Holybro's bench test: AIR2216II KV920 with the T1045II propeller at 16 V.
const BENCH: [Row; 15] = [
    row(30.0, 210.0, 0.03, 1.44, 4042.0),
    row(35.0, 259.0, 0.04, 1.87, 4469.0),
    row(40.0, 309.0, 0.05, 2.29, 4855.0),
    row(45.0, 373.0, 0.05, 2.86, 5301.0),
    row(50.0, 447.0, 0.06, 3.60, 5780.0),
    row(55.0, 536.0, 0.08, 4.53, 6298.0),
    row(60.0, 628.0, 0.09, 5.61, 6800.0),
    row(65.0, 729.0, 0.10, 6.78, 7281.0),
    row(70.0, 814.0, 0.11, 7.92, 7679.0),
    row(75.0, 906.0, 0.12, 9.20, 8096.0),
    row(80.0, 993.0, 0.14, 10.59, 8468.0),
    row(85.0, 1087.0, 0.15, 12.11, 8867.0),
    row(90.0, 1191.0, 0.16, 13.81, 9257.0),
    row(95.0, 1289.0, 0.18, 15.68, 9675.0),
    row(100.0, 1332.0, 0.18, 16.37, 9857.0),
];

/// The Gazebo model's motor constant, N·s², and its moment constant, m.
const GAZEBO_MOTOR: (f64, f64) = (8.548_58e-6, 0.016);

/// The Gazebo model's largest rotor speed, rad/s.
const GAZEBO_MAX_RAD_S: f64 = 1000.0;

type Failure = Box<dyn std::error::Error>;

fn loaded() -> Result<LoadedAirframe, Failure> {
    Ok(load_airframe("airframes/holybro-x500-v2.toml", X500)?)
}

/// Fails if the validation page does not quote `text`.
fn quoted(text: &str) {
    assert!(VALIDATION.contains(text), "{text}");
}

fn rad_s(rpm: f64) -> f64 {
    rpm * PI / 30.0
}

/// A fraction as a percentage to one decimal, without a negative zero.
fn percent(fraction: f64) -> f64 {
    libm::round(1000.0 * fraction) / 10.0 + 0.0
}

fn grams(newtons: f64) -> f64 {
    newtons / G0_M_S2 * 1000.0
}

/// One rotor's static thrust, N, and torque, N·m, at sea level on its tier 3 model.
fn static_loads(airframe: &Airframe, speed_rad_s: f64) -> Result<(f64, f64), Failure> {
    let rotor = airframe.rotors.first().ok_or("a rotor")?;
    let model = rotor_model(airframe, rotor, None)
        .map_err(|error| error.to_string())?
        .ok_or("a rotor model")?;
    assert_eq!(model.tier(), RotorTier::BemtOblique);
    let still = RelativeWind {
        axial_m_s: 0.0,
        edgewise_m_s: 0.0,
    };
    let loads = model.loads(speed_rad_s, still, rotor.spin.sense(), &sea_level())?;
    Ok((loads.thrust_n, loads.torque_n_m))
}

/// The first rotor's motor.
fn motor(airframe: &Airframe) -> Result<DcMotor, Failure> {
    let rotor = airframe.rotors.first().ok_or("a rotor")?;
    let train = drive_train(airframe, rotor, DEFAULT_PHYSICS_HZ)
        .map_err(|error| error.to_string())?
        .ok_or("a motor")?;
    match train.motor {
        MotorModel::Dc(motor) => Ok(motor),
        MotorModel::Lag(_) => Err("an electrical motor".into()),
    }
}

/// The duty cycle that holds a speed against a torque from `supply_v`, and the motor there, with
/// no current limit.
fn steady(
    airframe: &Airframe,
    (speed_rad_s, torque_n_m): (f64, f64),
    supply_v: f64,
) -> Result<(f64, OperatingPoint), Failure> {
    let motor = motor(airframe)?;
    let load = torque_n_m / (speed_rad_s * speed_rad_s);
    let duty = motor.duty_for_speed(speed_rad_s, supply_v, load);
    let input = DriveInput {
        duty,
        supply_v,
        drive: Drive {
            braking: Braking::Active,
            current_limit_a: None,
        },
    };
    Ok((duty, motor.operating_point(speed_rad_s, &input)))
}

/// Hover, by the allocator the flight uses.
fn hover(airframe: &Airframe) -> Result<Commands, Failure> {
    let request = Wrench {
        thrust_n: airframe.mass.mass_kg() * G0_M_S2,
        moment_b: Vec3::zero(),
    };
    Ok(Allocator::from_airframe(airframe)?.commands(request, BENCH_V)?)
}

/// One rotor's hover speed, rad/s, and torque, N·m.
fn hover_load(airframe: &Airframe) -> Result<(f64, f64), Failure> {
    let speed = *hover(airframe)?.speed_rad_s.first().ok_or("a rotor")?;
    Ok((speed, static_loads(airframe, speed)?.1))
}

/// A column of the bench test where one rotor makes `thrust_g`, straight between its rows.
fn bench_at(thrust_g: f64, column: fn(&Row) -> f64) -> Result<f64, Failure> {
    for (low, high) in BENCH.iter().zip(BENCH.iter().skip(1)) {
        if (low.thrust_g..=high.thrust_g).contains(&thrust_g) {
            let share = (thrust_g - low.thrust_g) / (high.thrust_g - low.thrust_g);
            return Ok(column(low) + share * (column(high) - column(low)));
        }
    }
    Err("the thrust is off the bench test".into())
}

/// A gain the file sets, SI.
fn gain(airframe: &Airframe, name: &str) -> Result<f64, Failure> {
    let controller = airframe.controller.as_ref().ok_or("a controller")?;
    assert_eq!(controller.kind, "cascaded-pid");
    let value = controller.gains.get(name).ok_or(name)?;
    Ok(*value)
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
fn the_rotor_matches_the_bench_test() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    for bench in BENCH {
        let (thrust, torque) = static_loads(&airframe, rad_s(bench.rpm))?;
        let ours_g = grams(thrust);
        quoted(&format!(
            "| {} % | {} | {} | {ours_g:.0} | {:+.1} | {:.2} | {torque:.4} |",
            bench.throttle_percent,
            bench.rpm,
            bench.thrust_g,
            percent(ours_g / bench.thrust_g - 1.0),
            bench.torque_n_m,
        ));
        let limit = if bench.throttle_percent <= 70.0 {
            0.01
        } else {
            0.06
        };
        assert!(
            (ours_g / bench.thrust_g - 1.0).abs() < limit,
            "{ours_g} g against {bench:?}"
        );
        // The torque is printed to 0.01 N·m: 5 % beyond the values that round to it.
        let (low, high) = (bench.torque_n_m - 0.005, bench.torque_n_m + 0.005);
        assert!(
            (0.95 * low..=1.05 * high).contains(&torque),
            "{torque} N m against {bench:?}"
        );
    }
    let propeller = airframe.propellers.get("t1045").ok_or("the propeller")?;
    let last = BENCH.last().ok_or("a row")?;
    assert!((grams(propeller.max_thrust_n.expect("a thrust")) - last.thrust_g).abs() < 1e-6);
    Ok(())
}

#[test]
fn the_motor_matches_the_bench_test() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    for bench in BENCH {
        let speed = rad_s(bench.rpm);
        let (_, torque) = static_loads(&airframe, speed)?;
        let (duty, point) = steady(&airframe, (speed, torque), BENCH_V)?;
        let gap = point.supply_current_a / bench.current_a - 1.0;
        quoted(&format!(
            "| {} % | {:.1} % | {:.2} | {:.2} | {:+.1} % |",
            bench.throttle_percent,
            100.0 * duty,
            bench.current_a,
            point.supply_current_a,
            percent(gap),
        ));
        let near_hover = (50.0..=90.0).contains(&bench.throttle_percent);
        let limit = if near_hover { 0.08 } else { 0.17 };
        assert!(gap.abs() < limit, "{gap} at {bench:?}");
        let throttle = bench.throttle_percent / 100.0;
        assert!((duty - throttle).abs() < 0.04, "{duty} at {bench:?}");
    }
    Ok(())
}

/// Minutes from full to the battery's cutoff at a constant `power_w`: at each thousandth of the
/// charge, the pack's current is the one whose power, through its resistance, is `power_w`.
fn endurance_min(airframe: &Airframe, power_w: f64) -> Result<f64, Failure> {
    let battery = airframe.battery.as_ref().ok_or("a battery")?;
    let cells = f64::from(battery.cells);
    let ohm = cells * battery.cell_resistance_ohm.ok_or("a resistance")?;
    let cutoff = cells * battery.cutoff_voltage_v.ok_or("a cutoff")?;
    let charge = OcvTable::new(&battery.ocv).map_err(|error| error.to_string())?;
    let mut seconds = 0.0;
    for step in 0_u32..1000 {
        let soc = 1.0 - (f64::from(step) + 0.5) / 1000.0;
        let open = cells * charge.voltage_v(soc);
        let volts = 0.5 * (open + libm::sqrt(open * open - 4.0 * ohm * power_w));
        if volts.is_nan() || volts < cutoff {
            break;
        }
        seconds += battery.capacity_a_s / 1000.0 * volts / power_w;
    }
    Ok(seconds / 60.0)
}

#[test]
fn hover_matches_holybros_figures() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    let commands = hover(&airframe)?;
    assert!(!commands.allocation.saturated);
    let thrust = airframe.mass.mass_kg() * G0_M_S2 / 4.0;
    let thrust_g = grams(thrust);
    let load = hover_load(&airframe)?;
    let (duty, point) = steady(&airframe, load, BENCH_V)?;
    let throttle = bench_at(thrust_g, |row| row.throttle_percent)?;
    let rpm = bench_at(thrust_g, |row| row.rpm)?;
    let amps = bench_at(thrust_g, |row| row.current_a)?;
    let ours_rpm = load.0 * 30.0 / PI;
    quoted(&format!("{thrust:.2} N ({thrust_g:.0} g)"));
    quoted(&format!("| Speed | {rpm:.0} rpm | {ours_rpm:.0} rpm |"));
    quoted(&format!(
        "| Throttle | {throttle:.1} % | {:.1} % |",
        100.0 * duty
    ));
    let current = point.supply_current_a;
    quoted(&format!("| Current | {amps:.2} A | {current:.2} A |"));
    assert!((ours_rpm / rpm - 1.0).abs() < 0.01);
    assert!((100.0 * duty - throttle).abs() < 1.0);
    assert!((current / amps - 1.0).abs() < 0.1);
    let power = 4.0 * point.electrical_power_w;
    let minutes = endurance_min(&airframe, power)?;
    quoted(&format!("{power:.0} W"));
    quoted(&format!("| Hover time | ~18 min | {minutes:.1} min |"));
    assert!((minutes / 18.0 - 1.0).abs() < 0.1, "{minutes} min");
    Ok(())
}

#[test]
fn hover_against_gazebos_motor_constant() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    let thrust = airframe.mass.mass_kg() * G0_M_S2 / 4.0;
    let (speed, torque) = hover_load(&airframe)?;
    // The same thrust, 5.06 N, is asked of both.
    assert!((thrust - 5.061).abs() < 1e-3, "{thrust}");
    let k_t = thrust / (speed * speed);
    let (gazebo_k_t, gazebo_moment_m) = GAZEBO_MOTOR;
    let gazebo_speed = libm::sqrt(thrust / gazebo_k_t);
    let faster = gazebo_speed / speed - 1.0;
    let moment_m = torque / thrust;
    quoted(&format!(
        "| Thrust constant | 8.549e-6 N·s² | {:.3}e-6 N·s² |",
        k_t * 1e6
    ));
    quoted(&format!(
        "| Hover speed | {gazebo_speed:.0} rad/s | {speed:.0} rad/s |"
    ));
    quoted(&format!(
        "| Torque per thrust | {:.1} mm | {:.1} mm |",
        1000.0 * gazebo_moment_m,
        1000.0 * moment_m
    ));
    let gazebo_most = gazebo_k_t * GAZEBO_MAX_RAD_S * GAZEBO_MAX_RAD_S;
    let propeller = airframe.propellers.get("t1045").ok_or("the propeller")?;
    quoted(&format!(
        "| Largest thrust | {gazebo_most:.2} N | {:.2} N |",
        propeller.max_thrust_n.ok_or("its thrust")?
    ));
    quoted(&format!("{:.0} % faster", 100.0 * faster));
    assert!((faster - 0.19).abs() < 0.01, "{faster}");
    Ok(())
}

#[test]
fn the_body_is_gazebos_and_heavier_in_inertia_than_its_known_parts() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    let mass = airframe.mass.mass_kg();
    // Two kilograms and four rotors.
    assert!((mass - (2.0 + 4.0 * 0.016_076_923)).abs() < 1e-6);
    let [i_xx, i_yy, i_zz] = airframe.mass.inertia_kg_m2().diagonal();
    assert!((i_xx - i_yy).abs() < 1e-12);
    // Each hub carries its 64 g motor and 12.5 g propeller; the rest is a box over the plates,
    // as tall as the Gazebo model's.
    let (arm, plate, height) = (0.25 * FRAC_1_SQRT_2, 0.144, 0.1);
    let hub = 4.0 * 0.0765;
    let rest = mass - hub;
    let level = hub * arm * arm + rest * (plate * plate + height * height) / 12.0;
    let upright = 2.0 * hub * arm * arm + rest * plate * plate / 6.0;
    quoted(&format!("| Roll and pitch | {i_xx:.4} | {level:.4} |"));
    quoted(&format!("| Yaw | {i_zz:.4} | {upright:.4} |"));
    assert!(level < i_xx && upright < i_zz);
    Ok(())
}

#[test]
fn the_rotors_are_px4s_motors() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    // Forward, right and spin: CA_ROTOR0 to CA_ROTOR3.
    let layout = [
        (1.0, 1.0, Spin::Ccw),
        (-1.0, -1.0, Spin::Ccw),
        (1.0, -1.0, Spin::Cw),
        (-1.0, 1.0, Spin::Cw),
    ];
    assert_eq!(airframe.rotors.len(), layout.len());
    for (rotor, (forward, right, spin)) in airframe.rotors.iter().zip(layout) {
        let arm = 0.25 * FRAC_1_SQRT_2;
        let expected = Vec3::new(forward * arm, right * arm, -0.06);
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
fn the_rate_gains_are_px4s_converted() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    // Newtons per unit of motor command at hover: the bench test from 50 to 55 % throttle.
    let slope = (536.0 - 447.0) / 1000.0 * G0_M_S2 / 0.05;
    let (speed, torque) = hover_load(&airframe)?;
    let ratio = torque / static_loads(&airframe, speed)?.0;
    let [level, _, upright] = airframe.mass.inertia_kg_m2().diagonal();
    let arm = 0.25 * FRAC_1_SQRT_2;
    let tilt = 4.0 * FRAC_1_SQRT_2 * arm * slope / level;
    let turn = 4.0 * ratio * slope / upright;
    // PX4's P, I and D: airframe 4019 for roll and pitch, the defaults for yaw.
    let axes = [
        ("roll", tilt, [0.14, 0.3, 0.004]),
        ("pitch", tilt, [0.14, 0.3, 0.004]),
        ("yaw", turn, [0.2, 0.1, 0.0]),
    ];
    for (axis, factor, px4) in axes {
        for (term, value) in ["p", "i", "d"].into_iter().zip(px4) {
            let name = format!("{axis}_rate_{term}");
            let ours = gain(&airframe, &name)?;
            let exact = value * factor;
            assert!(rounded(ours, exact), "{name}: {ours} against {exact}");
        }
    }
    Ok(())
}

#[test]
fn the_outer_gains_and_limits_are_px4s_defaults() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    let expected = [
        ("attitude_p", 4.0),
        ("yaw_p", 2.8),
        ("max_tilt_rate", 220.0 * PI / 180.0),
        ("max_yaw_rate", 200.0 * PI / 180.0),
        ("velocity_p", 1.8),
        ("velocity_i", 0.4),
        ("velocity_d", 0.2),
        ("velocity_z_p", 4.0),
        ("velocity_z_i", 2.0),
        ("velocity_z_d", 0.0),
        ("position_p", 0.95),
        ("position_z_p", 1.0),
        ("max_tilt", 45.0 * PI / 180.0),
        ("max_speed", 12.0),
        ("max_climb", 3.0),
        ("max_descent", 1.5),
    ];
    for (name, exact) in expected {
        let ours = gain(&airframe, name)?;
        assert!(rounded(ours, exact), "{name}: {ours} against {exact}");
    }
    Ok(())
}

#[test]
fn the_hover_scenario_passes() -> Result<(), Failure> {
    let scenario = load_scenario("scenarios/x500-hover.toml", HOVER)?;
    assert_eq!(scenario.airframe, "../airframes/holybro-x500-v2.toml");
    let flown = fly(&scenario, &loaded()?.airframe).map_err(|error| error.to_string())?;
    assert_eq!(flown.verdicts.len(), 5);
    for verdict in &flown.verdicts {
        assert!(verdict.passed(), "{verdict}");
    }
    Ok(())
}

#[test]
fn it_holds_its_hover_on_the_tier_3_model_it_names() -> Result<(), Failure> {
    let scenario = load_scenario("x500-tier-3", TIER_3)?;
    assert_eq!(scenario.rotor_tier, None);
    let flown = fly(&scenario, &loaded()?.airframe).map_err(|error| error.to_string())?;
    assert_eq!(flown.verdicts.len(), 2);
    for verdict in &flown.verdicts {
        assert!(verdict.passed(), "{verdict}");
    }
    Ok(())
}

/// Its motors reach their current limit before full command. The allocator knows the limit, so
/// the vehicle keeps its roll with every rotor at its largest thrust.
#[test]
fn it_holds_a_roll_at_full_thrust() -> Result<(), Failure> {
    let airframe = loaded()?.airframe;
    let demand = |roll_deg: f64| Setpoint::Angle {
        roll_rad: roll_deg * PI / 180.0,
        pitch_rad: 0.0,
        yaw_rate_rad_s: 0.0,
        thrust_n: 100.0,
    };
    let mut flown = hovering(&airframe, demand(0.0))?;
    assert!(!flown.model().at_full_thrust());
    record(&mut flown, 1000, Response::Roll);
    assert!(flown.model().at_full_thrust());
    assert!(flown.model().commands().iter().all(|duty| *duty < 1.0));
    flown.model_mut().set_mode(Mode::Hold(demand(20.0)))?;
    let rolls = record(&mut flown, 4000, Response::Roll);
    for roll in rolls.iter().skip(2000) {
        let degrees = roll * 180.0 / PI;
        assert!((degrees - 20.0).abs() < 0.5, "{degrees}");
    }
    Ok(())
}
