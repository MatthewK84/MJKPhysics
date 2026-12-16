//! The allocator from the airframe file (#25): the example quadrotor's effectiveness comes from
//! its geometry and tier 0 coefficients, its commands hold the allocated thrusts in steady state
//! at the bus voltage, its full-command thrust follows the voltage, a current above the limit is
//! flagged, and every refusal is named.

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
    assert!(commands.over_current.iter().all(|over| !over));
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
    let airframe = airframe(EXAMPLE)?;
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

#[test]
fn a_current_above_the_limit_is_flagged() -> Result<(), Failure> {
    let text = EXAMPLE.replace(
        "max_current = { value = 15, unit = \"A\", source = \"illustrative\" }",
        "max_current = { value = 2, unit = \"A\", source = \"illustrative\" }",
    );
    let airframe = airframe(&text)?;
    let allocator = Allocator::from_airframe(&airframe)?;
    let weight = airframe.mass.mass_kg() * G0_M_S2;
    let hover = Wrench {
        thrust_n: weight,
        moment_b: Vec3::zero(),
    };
    let commands = allocator.commands(hover, BUS_V)?;
    assert_eq!(
        commands.over_current,
        [true, true, true, true, false, false, false, false]
    );
    let idle = Wrench {
        thrust_n: 0.0,
        moment_b: Vec3::zero(),
    };
    let quiet = allocator.commands(idle, BUS_V)?;
    assert!(quiet.over_current.iter().all(|over| !over));
    Ok(())
}

#[test]
fn a_current_exactly_at_the_limit_is_not_flagged() -> Result<(), Failure> {
    // With no thrust the steady current is the no-load current, 0.4 A, exactly the limit.
    let text = EXAMPLE.replace(
        "max_current = { value = 15, unit = \"A\", source = \"illustrative\" }",
        "max_current = { value = 0.4, unit = \"A\", source = \"illustrative\" }",
    );
    let allocator = Allocator::from_airframe(&airframe(&text)?)?;
    let idle = Wrench {
        thrust_n: 0.0,
        moment_b: Vec3::zero(),
    };
    let commands = allocator.commands(idle, BUS_V)?;
    assert!(commands.over_current.iter().all(|over| !over));
    let lift = Wrench {
        thrust_n: 1.0,
        moment_b: Vec3::zero(),
    };
    let above = allocator.commands(lift, BUS_V)?;
    assert!(above.over_current.iter().take(4).all(|over| *over));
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
    assert!(commands.over_current.iter().all(|over| !over));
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
