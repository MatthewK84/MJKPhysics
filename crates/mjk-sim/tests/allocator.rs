//! The allocator from the airframe file (#25): the example quadrotor's effectiveness comes from
//! its geometry and tier 0 coefficients, its commands hold the allocated thrusts in steady state
//! at the bus voltage, its largest thrust follows the voltage and the current limit, and every
//! refusal is named.

use mjk_aero::propulsion::DcMotor;
use mjk_aero::rotor::{RotorModel, RotorTier};
use mjk_control::allocation::{AllocationError, Wrench};
use mjk_env::G0_M_S2;
use mjk_math::Vec3;
use mjk_sim::allocator::{Allocator, AllocatorError};
use mjk_sim::config::{Airframe, load_airframe, rotor_model};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const VALID: &str = include_str!("fixtures/airframe/valid.toml");
const BUS_V: f64 = 11.1;

type Failure = Box<dyn std::error::Error>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("test.toml", text)?.airframe)
}

fn same(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs().max(1.0)
}

/// The example's tier 0 coefficients, `(k_T, k_Q)`.
fn coefficients(airframe: &Airframe) -> Result<(f64, f64), Failure> {
    let rotor = airframe.rotors.first().ok_or("a rotor")?;
    let model = rotor_model(airframe, rotor, Some(RotorTier::Coefficients))
        .map_err(|error| error.to_string())?;
    match model {
        Some(RotorModel::Coefficients(c)) => Ok((c.thrust_n_s2(), c.torque_n_m_s2())),
        _ => Err("tier 0 coefficients".into()),
    }
}

/// The example's motor, 920 rpm/V, 0.117 Ω, 0.4 A with no load.
fn example_motor() -> Result<DcMotor, Failure> {
    let kv = 920.0 * core::f64::consts::PI / 30.0;
    Ok(DcMotor::new(kv, 0.117, 0.4, 8.5e-5).map_err(|error| error.to_string())?)
}

/// The example with its motors limited to `motor_a` and its ESCs to `esc_a`, from 15 A and 20 A.
fn limited_to(motor_a: f64, esc_a: f64) -> Result<Airframe, Failure> {
    let limit = |amps: f64| {
        format!("max_current = {{ value = {amps}, unit = \"A\", source = \"illustrative\" }}")
    };
    let text = EXAMPLE
        .replace(&limit(20.0), &limit(esc_a))
        .replace(&limit(15.0), &limit(motor_a));
    airframe(&text)
}

/// A current that no motor here reaches, A.
const FREE_A: f64 = 1000.0;

#[test]
fn hover_commands_hold_a_quarter_of_the_weight_each() -> Result<(), Failure> {
    let airframe = airframe(EXAMPLE)?;
    let allocator = Allocator::from_airframe(&airframe)?;
    let weight = airframe.mass.mass_kg() * G0_M_S2;
    let request = Wrench {
        thrust_n: weight,
        moment_b: Vec3::zero(),
    };
    let commands = allocator.commands(request, BUS_V)?;
    assert!(!commands.allocation.saturated);
    let (k_t, k_q) = coefficients(&airframe)?;
    let motor = example_motor()?;
    let rows = commands
        .allocation
        .thrust_n
        .iter()
        .zip(commands.duty)
        .zip(commands.speed_rad_s)
        .take(4);
    for ((thrust, duty), held) in rows {
        assert!(same(*thrust, weight / 4.0, 1e-12), "{thrust}");
        assert!(duty > 0.0 && duty < 1.0, "{duty}");
        let speed = motor.steady_speed_quadratic(duty * BUS_V, k_q);
        assert!(same(k_t * speed * speed, *thrust, 1e-9), "{duty}: {speed}");
        assert!(same(held, speed, 1e-9 * speed), "{held} vs {speed}");
    }
    Ok(())
}

#[test]
fn the_torque_ratio_is_the_coefficients() -> Result<(), Failure> {
    // The frame moved 40 mm to the right puts the center of gravity off the rotors' center.
    let text = EXAMPLE.replacen(
        "position = { value = [0, 0, 0], unit = \"mm\", source = \"illustrative\" }",
        "position = { value = [0, 40, 0], unit = \"mm\", source = \"illustrative\" }",
        1,
    );
    let airframe = airframe(&text)?;
    let allocator = Allocator::from_airframe(&airframe)?;
    let (k_t, k_q) = coefficients(&airframe)?;
    let matrix = allocator.effectiveness().matrix();
    let yaw = matrix[3][0];
    assert!(same(yaw, k_q / k_t, 1e-12), "{yaw} vs {}", k_q / k_t);
    let roll = matrix[1][0];
    let cg_y = airframe.mass.cg_m().y;
    assert!(cg_y > 1e-3, "{cg_y}");
    assert!(same(roll, -(0.1591 - cg_y), 1e-12), "{roll}");
    Ok(())
}

#[test]
fn full_command_thrust_follows_the_bus_voltage() -> Result<(), Failure> {
    let airframe = limited_to(FREE_A, FREE_A)?;
    let allocator = Allocator::from_airframe(&airframe)?;
    let (k_t, k_q) = coefficients(&airframe)?;
    let motor = example_motor()?;
    let low = allocator.max_thrust_n(10.0);
    let high = allocator.max_thrust_n(12.6);
    let speed = motor.steady_speed_quadratic(12.6, k_q);
    assert!(same(high[0], k_t * speed * speed, 1e-12));
    assert!(low[0] < high[0]);
    assert!(low.iter().skip(4).all(|limit| limit.abs() < 1e-300));
    let request = Wrench {
        thrust_n: 100.0,
        moment_b: Vec3::zero(),
    };
    let flat_out = allocator.commands(request, 12.6)?;
    assert!(flat_out.allocation.saturated);
    for duty in flat_out.duty.iter().take(4) {
        assert!(same(*duty, 1.0, 1e-12), "{duty}");
    }
    let dead = allocator.max_thrust_n(1e-3);
    assert!(dead.iter().all(|limit| limit.abs() < 1e-300), "{dead:?}");
    Ok(())
}

/// More thrust than the example has.
const FLAT_OUT: Wrench = Wrench {
    thrust_n: 100.0,
    moment_b: Vec3::zero(),
};

/// Eq. (ALLOC-9): at its largest thrust a rotor draws the limit, below full command.
#[test]
fn a_current_limit_bounds_the_thrust() -> Result<(), Failure> {
    let airframe = limited_to(5.0, 20.0)?;
    let (k_t, k_q) = coefficients(&airframe)?;
    let motor = example_motor()?;
    let commands = Allocator::from_airframe(&airframe)?.commands(FLAT_OUT, BUS_V)?;
    assert!(commands.allocation.saturated);
    assert_eq!(
        commands.current_limited,
        [true, true, true, true, false, false, false, false]
    );
    let rows = commands
        .max_thrust_n
        .iter()
        .zip(commands.allocation.thrust_n)
        .zip(commands.duty)
        .take(4);
    for ((most, thrust), duty) in rows {
        assert!(same(thrust, *most, 1e-12), "{thrust} of {most}");
        assert!(duty < 1.0, "{duty}");
        let speed = (most / k_t).sqrt();
        assert!(same(
            motor.steady_speed_quadratic(duty * BUS_V, k_q),
            speed,
            1e-9
        ));
        let amps = 0.4 + k_q * speed * speed * motor.kv_rad_s_v();
        assert!(same(amps, 5.0, 1e-9), "{amps}");
    }
    Ok(())
}

#[test]
fn the_lower_of_the_voltage_and_the_current_bounds_the_thrust() -> Result<(), Failure> {
    let free = Allocator::from_airframe(&limited_to(FREE_A, FREE_A)?)?;
    let limited = Allocator::from_airframe(&limited_to(5.0, 20.0)?)?;
    let esc = Allocator::from_airframe(&limited_to(FREE_A, 5.0)?)?;
    let same_bits = |a: f64, b: f64| a.to_bits() == b.to_bits();
    // At 4 V full command draws less than 5 A; at 12 V it would draw more.
    let (low, low_free) = (limited.max_thrust_n(4.0), free.max_thrust_n(4.0));
    assert!(same_bits(low[0], low_free[0]), "{low:?} vs {low_free:?}");
    let (high, high_free) = (limited.max_thrust_n(12.0), free.max_thrust_n(12.0));
    assert!(high[0] < high_free[0], "{high:?} vs {high_free:?}");
    assert!(same_bits(high[0], limited.max_thrust_n(12.6)[0]));
    // The ESC's limit bounds it as the motor's does.
    assert!(same_bits(high[0], esc.max_thrust_n(12.0)[0]));
    assert_eq!(limited.commands(FLAT_OUT, 4.0)?.current_limited, [false; 8]);
    Ok(())
}

#[test]
fn a_limit_no_higher_than_the_no_load_current_leaves_no_thrust() -> Result<(), Failure> {
    for limit_a in [0.4, 0.2] {
        let allocator = Allocator::from_airframe(&limited_to(limit_a, 20.0)?)?;
        let limits = allocator.max_thrust_n(BUS_V);
        assert!(
            limits.iter().all(|limit| limit.abs() < 1e-300),
            "{limits:?}"
        );
    }
    Ok(())
}

#[test]
fn a_current_limit_is_blamed_only_where_it_is_the_lower() -> Result<(), Failure> {
    // Limited to its no-load current, the motor cannot turn from any bus. At 0.01 V the voltage
    // cannot turn it either: both speeds are zero, and the current limit is not what stops it.
    let allocator = Allocator::from_airframe(&limited_to(0.4, 20.0)?)?;
    let at_bus_v = allocator.commands(FLAT_OUT, BUS_V)?;
    assert_eq!(at_bus_v.current_limited[..4], [true; 4]);
    let flat = allocator.commands(FLAT_OUT, 0.01)?;
    assert_eq!(flat.current_limited, [false; 8]);
    Ok(())
}

#[test]
fn a_lag_motor_commands_speed_over_its_maximum() -> Result<(), Failure> {
    let text = EXAMPLE.replace(
        "kv = { value = 920, unit = \"rpm/V\", source = \"illustrative\" }
resistance = { value = 117, unit = \"mohm\", source = \"illustrative\" }
no_load_current = { value = 0.4, unit = \"A\", source = \"illustrative\" }",
        "time_constant = { value = 40, unit = \"ms\", source = \"illustrative\" }
max_speed = { value = 9000, unit = \"rpm\", source = \"illustrative\" }",
    );
    let airframe = airframe(&text)?;
    let allocator = Allocator::from_airframe(&airframe)?;
    let (k_t, _) = coefficients(&airframe)?;
    let max_speed = 9000.0 * core::f64::consts::PI / 30.0;
    let limits = allocator.max_thrust_n(BUS_V);
    assert!(same(limits[0], k_t * max_speed * max_speed, 1e-12));
    let hover = Wrench {
        thrust_n: 8.0,
        moment_b: Vec3::zero(),
    };
    let commands = allocator.commands(hover, BUS_V)?;
    let speed = (2.0 / k_t).sqrt();
    assert!(
        same(commands.duty[0], speed / max_speed, 1e-12),
        "{}",
        commands.duty[0]
    );
    assert_eq!(commands.current_limited, [false; 8]);
    Ok(())
}

#[test]
fn every_refusal_is_named() -> Result<(), Failure> {
    let bare = airframe(VALID)?;
    let unmodeled = Allocator::from_airframe(&bare);
    assert!(
        matches!(unmodeled, Err(AllocatorError::Model(_))),
        "{unmodeled:?}"
    );
    let unpowered = airframe(&EXAMPLE.replace("motor = \"2212-920\"\n", ""))?;
    assert_eq!(
        Allocator::from_airframe(&unpowered),
        Err(AllocatorError::NoMotor { index: 0 })
    );
    let one_way = airframe(&EXAMPLE.replace("spin = \"cw\"", "spin = \"ccw\""))?;
    assert_eq!(
        Allocator::from_airframe(&one_way),
        Err(AllocatorError::Allocation(AllocationError::Rank))
    );
    let allocator = Allocator::from_airframe(&airframe(EXAMPLE)?)?;
    let hover = Wrench {
        thrust_n: 10.0,
        moment_b: Vec3::zero(),
    };
    for bus_v in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let refused = allocator.commands(hover, bus_v);
        assert!(
            matches!(refused, Err(AllocatorError::Voltage { .. })),
            "{refused:?}"
        );
    }
    let lost = Wrench {
        thrust_n: f64::NAN,
        moment_b: Vec3::zero(),
    };
    assert_eq!(
        allocator.commands(lost, BUS_V),
        Err(AllocatorError::Allocation(AllocationError::Request))
    );
    Ok(())
}

#[test]
fn every_refusal_reads_plainly() {
    let messages = [
        (
            AllocatorError::NoCoefficients { index: 1 },
            "rotor 1 has no propeller to give its thrust coefficients",
        ),
        (AllocatorError::NoMotor { index: 2 }, "rotor 2 has no motor"),
        (
            AllocatorError::Voltage { bus_v: -1.0 },
            "the bus voltage must be positive and finite; found -1",
        ),
        (
            AllocatorError::Allocation(AllocationError::Rank),
            "the rotors cannot produce thrust, roll, pitch and yaw independently",
        ),
    ];
    for (error, wanted) in messages {
        assert_eq!(error.to_string(), wanted);
    }
}
