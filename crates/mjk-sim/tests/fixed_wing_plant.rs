//! The fixed-wing plant (#46): thrust against airspeed at fixed throttle through the whole
//! aircraft, the propeller's reaction and gyroscopic moments, the same flight in two charts, the
//! rotor tiers and a battery in place of the published data, the servos, and what is refused.

use mjk_aero::actuator::MAX_SURFACES;
use mjk_aero::fixed_wing::Deflections;
use mjk_aero::propulsion::{MotorSpeed, PowerState};
use mjk_aero::rotor::RotorTier;
use mjk_dynamics::{
    Coordinates, LieSystem, RigidBodyCoordinates, RigidBodyState, Rk4, Rkmk4, System, World,
};
use mjk_env::wind::{Profile, SteadyWind, WindSample};
use mjk_env::{Air, G0_M_S2};
use mjk_math::{Body, Rotation, Vec3, state_hash};
use mjk_sim::config::{Airframe, load_airframe, sea_level};
use mjk_sim::flight::fixed_wing::{
    ControlInputs, FixedWingPlant, FixedWingState, FixedWingTangent, HeldInputs, OpenLoopWing,
    PropulsorChoice, Servos, SpeedTier,
};

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const HZ: u32 = 1000;

type Failure = Box<dyn std::error::Error>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("test.toml", text)?.airframe)
}

fn air(density_kg_m3: f64) -> Air {
    Air {
        density_kg_m3,
        ..sea_level()
    }
}

fn plant(text: &str, choice: PropulsorChoice, density: f64) -> Result<FixedWingPlant, Failure> {
    let airframe = airframe(text)?;
    Ok(FixedWingPlant::from_airframe(
        &airframe,
        choice,
        air(density),
        HZ,
    )?)
}

/// Level, flying north at `velocity_b` with body rates `omega_b`, the propeller at `speed_rad_s`.
fn flying(velocity_b: [f64; 3], omega_b: [f64; 3], speed_rad_s: f64) -> FixedWingState {
    let mut body = RigidBodyState::at_rest(Vec3::new(0.0, 0.0, -100.0), Rotation::identity());
    body.velocity_m_s = body.q_wb.rotate(Vec3::from_array(velocity_b));
    body.omega_rad_s = Vec3::from_array(omega_b);
    FixedWingState {
        body: RigidBodyCoordinates::from(body),
        power: PowerState {
            speeds: [MotorSpeed { speed_rad_s }],
            ..PowerState::default()
        },
        servos: Servos::default(),
    }
}

fn throttle(duty: f64) -> HeldInputs {
    HeldInputs {
        duty,
        surfaces_rad: [0.0; MAX_SURFACES],
    }
}

fn norm(left: Vec3<Body>, right: Vec3<Body>) -> f64 {
    (left - right).norm()
}

/// `text` with `old`, found once, replaced by `new`.
fn swap(text: &str, old: &str, new: &str) -> Result<String, Failure> {
    if text.matches(old).count() != 1 {
        return Err(format!("`{old}` is not there once").into());
    }
    Ok(text.replacen(old, new, 1))
}

// ---------------------------------------------------------------- the propeller

/// Thrust at airspeeds and full throttle, from the reference in mjk-aero's tests.
#[test]
fn the_aerosondes_thrust_falls_with_airspeed_as_the_textbook_says() -> Result<(), Failure> {
    let mut plant = plant(AEROSONDE, PropulsorChoice::default(), 1.2682)?;
    assert_eq!(plant.propulsor().speed_tier(), SpeedTier::Steady);
    plant.hold(&throttle(1.0));
    for (airspeed, thrust) in [
        (0.0, 84.569_529_099),
        (10.0, 70.297_975_906),
        (25.0, 37.779_480_554),
        (40.0, -8.746_701_286),
    ] {
        let state = flying([airspeed, 0.0, 0.0], [0.0; 3], 0.0);
        let loads = plant.loads(&state).ok_or("loads")?;
        assert!((loads.push.propeller.thrust_n - thrust).abs() < 1e-8);
        assert!((loads.push.force_b.x - thrust).abs() < 1e-8);
    }
    let still = flying([0.0; 3], [0.0; 3], 0.0);
    let bus = plant.bus(&still).ok_or("a bus")?;
    // The motor's current carries 2.4012793 N·m and friction: Q·K_v + I₀.
    let current = 2.401_279_338_376 * 145.0 * core::f64::consts::TAU / 60.0 + 1.5;
    assert!((bus.voltage_v - 44.4).abs() < 1e-12);
    assert!((bus.current_a - current).abs() < 1e-7, "{bus:?}");
    Ok(())
}

/// The X8's motor settles where the reference's torques balance, then holds that thrust.
#[test]
fn the_x8s_motor_settles_at_the_published_thrust() -> Result<(), Failure> {
    let mut plant = plant(X8, PropulsorChoice::default(), 1.2)?;
    assert_eq!(plant.propulsor().speed_tier(), SpeedTier::Dynamic);
    plant.hold(&throttle(1.0));
    let step_s = 1e-3;
    for (airspeed, speed, thrust) in [
        (0.0, 923.082_835_016, 57.979_959_096),
        (18.0, 911.826_358_713, 42.146_503_101),
    ] {
        let mut state = flying([airspeed, 0.0, 0.0], [0.0; 3], 0.0);
        for _ in 0..2000 {
            let rate = plant.rate(0.0, &state).power;
            state.power = (state.power + rate * step_s).project();
        }
        let push = plant.loads(&state).ok_or("loads")?.push;
        assert!((push.speed_rad_s - speed).abs() < 1e-7, "{push:?}");
        assert!((push.propeller.thrust_n - thrust).abs() < 1e-7);
    }
    let steady = PropulsorChoice {
        speed: Some(SpeedTier::Steady),
        ..PropulsorChoice::default()
    };
    let mut quick = self::plant(X8, steady, 1.2)?;
    quick.hold(&throttle(1.0));
    let fast = flying([18.0, 0.0, 0.0], [0.0; 3], 0.0);
    let found = quick.loads(&fast).ok_or("loads")?.push.speed_rad_s;
    assert!((found - 911.826_358_713).abs() < 1e-8);
    Ok(())
}

#[test]
fn the_propeller_rolls_the_airframe_back_and_resists_turning() -> Result<(), Failure> {
    let mut plant = plant(X8, PropulsorChoice::default(), 1.2)?;
    plant.hold(&throttle(0.8));
    let inertia = 3.46e-4;
    let omega = Vec3::new(0.3, -0.5, 0.7);
    let state = flying([18.0, 0.0, 1.0], omega.to_array(), 600.0);
    let loads = plant.loads(&state).ok_or("loads")?;
    let torque = loads.push.propeller.torque_n_m;
    assert!(torque > 0.0);
    // On the axis through the center of mass, thrust has no moment: only the reaction, to the left.
    assert!(norm(loads.push.moment_b, Vec3::new(-torque, 0.0, 0.0)) < 1e-15);
    let (power, moment_b) = plant.propulsor().turn(&state.power, torque, omega);
    let [MotorSpeed { speed_rad_s: rate }] = power.speeds;
    // Motor torque less load over inertia, and −[I·Ω̇, I·Ω·r, −I·Ω·q] (the X8 paper's Eq. 11).
    let volts = 0.8 * 15.8;
    let motor = 0.0157 * (volts - 600.0 * 0.0157) / 0.017;
    assert!((rate - (motor - torque) / inertia).abs() < 1e-7);
    let gyroscopic = Vec3::new(
        inertia * rate,
        inertia * 600.0 * omega.z,
        -inertia * 600.0 * omega.y,
    );
    assert!(norm(moment_b, -gyroscopic) < 1e-12, "{moment_b:?}");
    Ok(())
}

#[test]
fn an_offset_propeller_pitches_the_aircraft() -> Result<(), Failure> {
    let raised = "value = [-0.30, 0.0, -0.1]";
    let lowered = "cg = { value = [0.0, 0.0, 0.1]";
    let above = swap(X8, "value = [-0.30, 0.0, 0.0]", raised)?;
    let beneath = swap(X8, "cg = { value = [0.0, 0.0, 0.0]", lowered)?;
    // A propeller raised by 10 cm, or a center of mass lowered by as much.
    for text in [above, beneath] {
        let mut plant = plant(&text, PropulsorChoice::default(), 1.2)?;
        plant.hold(&throttle(0.8));
        let state = flying([18.0, 0.0, 0.0], [0.0; 3], 700.0);
        let push = plant.loads(&state).ok_or("loads")?.push;
        // Thrust above the center of mass pushes the nose down.
        let pitch = -0.1 * push.propeller.thrust_n;
        assert!(push.propeller.thrust_n > 0.0);
        assert!((push.moment_b.y - pitch).abs() < 1e-14, "{push:?}");
    }
    Ok(())
}

/// The X8 with its polynomials written as a table of the tier `table`.
fn tabulated() -> Result<String, Failure> {
    let start = X8.find("[propellers.cam14x8.polynomials]").ok_or("start")?;
    let end = X8.find("[motors.a40]").ok_or("end")?;
    let mut table = String::new();
    for index in 0..=24_u32 {
        let ratio = f64::from(index) * 0.05;
        let thrust = 0.14 + ratio * (-0.03 + ratio * (-0.237 + ratio * 0.0847));
        let torque = 0.0082 + ratio * (0.0112 - ratio * 0.0211);
        let power = core::f64::consts::TAU * torque;
        let field = |name: &str, value: f64| {
            format!("{name} = {{ value = {value:?}, unit = \"1\", source = \"low-hansen\" }}\n")
        };
        table.push_str("[[propellers.cam14x8.table]]\n");
        table.push_str(&field("advance_ratio", ratio));
        table.push_str(&field("thrust_coefficient", thrust));
        table.push_str(&field("power_coefficient", power));
    }
    let before = X8.get(..start).ok_or("before")?;
    let after = X8.get(end..).ok_or("after")?;
    Ok(format!("{before}{table}\n{after}"))
}

/// Another tier's propeller meets the wind at its own hub (#54): the same loads when the wind only
/// carries the aircraft along, and others in air that turns.
#[test]
fn another_rotor_tier_meets_the_wind_at_its_hub() -> Result<(), Failure> {
    let choice = PropulsorChoice {
        tier: Some(RotorTier::Table),
        ..PropulsorChoice::default()
    };
    // Above the center of mass, where air that pitches moves forward or back.
    let raised = swap(&tabulated()?, "[-0.30, 0.0, 0.0]", "[-0.30, 0.0, -0.1]")?;
    let still = plant(&raised, choice, 1.2)?;
    let state = flying([18.0, 0.0, 0.0], [0.0; 3], 500.0);
    let thrust = |own: &FixedWingPlant, y: &FixedWingState| {
        let loads = own.loads(y);
        loads.map_or(f64::NAN, |loads| loads.push.propeller.thrust_n)
    };
    let steady = SteadyWind::new(9.0, 4.0, 10.0, Profile::Uniform)?;
    let mut wind = WindSample::steady(steady, 100.0);
    let mut carried = state;
    carried.body.velocity += wind.at(Vec3::zero());
    let mut blown = still.clone();
    blown.set_wind(wind);
    let wanted = thrust(&still, &state);
    assert!((thrust(&blown, &carried) - wanted).abs() < 1e-9);
    wind.rotation_rad_s = Vec3::new(0.0, 5.0, 0.0);
    blown.set_wind(wind);
    let turned = thrust(&blown, &carried);
    assert!((turned - wanted).abs() > 1e-3, "{turned} N for {wanted} N");
    Ok(())
}

#[test]
fn another_rotor_tier_pushes_alike() -> Result<(), Failure> {
    let polynomials = plant(X8, PropulsorChoice::default(), 1.2)?;
    let choice = PropulsorChoice {
        tier: Some(RotorTier::Table),
        ..PropulsorChoice::default()
    };
    let table = plant(&tabulated()?, choice, 1.2)?;
    let speed = 500.0;
    let step = speed / core::f64::consts::TAU * 14.0 * 0.0254;
    for ratio in [0.2, 0.5, 0.9] {
        let state = flying([ratio * step, 0.0, 0.0], [0.0; 3], speed);
        let wanted = polynomials.loads(&state).ok_or("loads")?;
        let found = table.loads(&state).ok_or("loads")?;
        assert!(norm(found.push.force_b, wanted.push.force_b) < 1e-11);
        assert!(norm(found.push.moment_b, wanted.push.moment_b) < 1e-12);
        let (one, other) = (found.push.propeller, wanted.push.propeller);
        assert!((one.thrust_coefficient - other.thrust_coefficient).abs() < 1e-13);
        assert!((one.advance_ratio - ratio).abs() < 1e-13);
        assert!(norm(found.aero.force_b, wanted.aero.force_b) < 1e-11);
    }
    let still = table.loads(&flying([0.0; 3], [0.0; 3], 0.0));
    let push = still.ok_or("loads")?.push;
    assert!(push.force_b.norm() <= 0.0 && push.propeller.thrust_coefficient.abs() <= 0.0);
    // Stopped in the wind, the advance ratio is held as the polynomials' is.
    let stopped = table.loads(&flying([10.0, 0.0, 0.0], [0.0; 3], 0.0));
    let ratio = stopped.ok_or("loads")?.push.propeller.advance_ratio;
    assert!((ratio - 2.0).abs() < 1e-15, "{ratio}");
    Ok(())
}

#[test]
fn a_battery_sags_and_cuts_out() -> Result<(), Failure> {
    let supply = "[supply]\nvoltage = { value = 15.8, unit = \"V\", source = \"low-hansen\", uncertainty = 0.6 }\n";
    let battery = "[battery]\n\
        cells = { value = 4, unit = \"1\", source = \"gryte\" }\n\
        capacity = { value = 5000, unit = \"mAh\", source = \"gryte\" }\n\
        cell_resistance = { value = 5, unit = \"mohm\", source = \"gryte\" }\n\
        cutoff_voltage = { value = 3.6, unit = \"V\", source = \"gryte\" }\n\
        ocv = [\n\
        { soc = { value = 0, unit = \"1\", source = \"gryte\" }, voltage = { value = 3.0, unit = \"V\", source = \"gryte\" } },\n\
        { soc = { value = 1, unit = \"1\", source = \"gryte\" }, voltage = { value = 4.2, unit = \"V\", source = \"gryte\" } },\n\
        ]\n";
    let mut plant = plant(&swap(X8, supply, battery)?, PropulsorChoice::default(), 1.2)?;
    plant.hold(&throttle(1.0));
    let fresh = plant.clone();
    let state = flying([18.0, 0.0, 0.0], [0.0; 3], 900.0);
    let bus = plant.bus(&state).ok_or("a bus")?;
    assert!((bus.voltage_v - (16.8 - 0.02 * bus.current_a)).abs() < 1e-12);
    let drawn = plant.rate(0.0, &state).power.battery.charge_drawn_a_s;
    assert!((drawn - bus.current_a).abs() < 1e-12);
    let controls = ControlInputs {
        throttle: 1.0,
        ..ControlInputs::default()
    };
    let mut slow = flying([18.0, 0.0, 0.0], [0.0; 3], 0.0);
    slow.power.battery.charge_drawn_a_s = 9000.0;
    let mut world = World::new(OpenLoopWing::new(plant, controls), Rk4, slow, HZ)
        .map_err(|error| format!("{error:?}"))?;
    world.step();
    let event = world.model().cutoff().ok_or("a cutoff")?;
    assert!(event.cell_voltage_v < 3.6);
    let after = world.model().plant().bus(world.current()).ok_or("a bus")?;
    assert!(after.voltage_v.abs() <= 0.0);
    // The latch is part of the fingerprint.
    let mut cut = world.model().plant().clone();
    cut.hold(&throttle(1.0));
    assert!(cut.propulsor().power().is_some());
    assert_ne!(state_hash(&cut), state_hash(&fresh));
    Ok(())
}

// ---------------------------------------------------------------- the whole aircraft

#[test]
fn at_rest_without_power_it_only_falls() -> Result<(), Failure> {
    for text in [AEROSONDE, X8] {
        let plant = plant(text, PropulsorChoice::default(), 1.2)?;
        let rate = plant.rate(0.0, &flying([0.0; 3], [0.0; 3], 0.0));
        let fall = rate.body.velocity - Vec3::new(0.0, 0.0, G0_M_S2);
        assert!(fall.norm() < 1e-14 && rate.body.angular_velocity.norm() < 1e-14);
        let heavier = plant.with_gravity(Vec3::new(0.0, 0.0, 9.81));
        assert!((heavier.gravity_m_s2().z - 9.81).abs() < 1e-15);
        let quick = heavier.rate(0.0, &flying([0.0; 3], [0.0; 3], 0.0));
        assert!((quick.body.velocity.z - 9.81).abs() < 1e-14);
    }
    Ok(())
}

/// The forces and moments add up to `m·v̇` and Euler's equation.
#[test]
fn the_rates_are_the_loads_over_the_inertia() -> Result<(), Failure> {
    let mut plant = plant(X8, PropulsorChoice::default(), 1.2)?;
    plant.hold(&throttle(0.6));
    let state = flying([17.0, -1.0, 2.0], [0.4, 0.2, -0.3], 550.0);
    let loads = plant.loads(&state).ok_or("loads")?;
    let rate = plant.rate(0.0, &state);
    let force = loads.aero.force_b + loads.push.force_b;
    let acceleration = force / 3.364 + Vec3::new(0.0, 0.0, G0_M_S2);
    assert!(
        (rate.body.velocity.to_array())
            .iter()
            .zip(acceleration.to_array())
            .all(|(found, wanted)| (found - wanted).abs() < 1e-12)
    );
    let omega = Vec3::<Body>::new(0.4, 0.2, -0.3);
    let torque = loads.push.propeller.torque_n_m;
    let (_, inertial) = plant.propulsor().turn(&state.power, torque, omega);
    let inertia = plant.props().inertia_kg_m2();
    let spin = inertia * rate.body.angular_velocity + omega.cross(inertia * omega);
    let moment = loads.aero.moment_b + loads.push.moment_b + inertial;
    assert!(norm(spin, moment) < 1e-12, "{spin:?} {moment:?}");
    let total = norm(
        loads.total.moment_b,
        loads.aero.moment_b + loads.push.moment_b,
    );
    assert!(total < 1e-15);
    Ok(())
}

/// A gentle flight with every control used, by one integrator.
fn flight(text: &str, hz: u32, chart: bool) -> Result<FixedWingState, Failure> {
    let airframe = airframe(text)?;
    let choice = PropulsorChoice::default();
    let plant = FixedWingPlant::from_airframe(&airframe, choice, air(1.2), hz)?;
    let controls = ControlInputs {
        deflections: Deflections {
            elevator_rad: -0.04,
            aileron_rad: 0.01,
            rudder_rad: 0.0,
        },
        throttle: 0.5,
    };
    let start = flying([22.0, 0.5, 1.0], [0.1, 0.0, 0.0], 500.0);
    let model = OpenLoopWing::new(plant, controls);
    let failed = |error| format!("{error:?}");
    if chart {
        let mut world = World::new(model, Rkmk4, start, hz).map_err(failed)?;
        (0..hz).for_each(|_| world.step());
        return Ok(*world.current());
    }
    let mut world = World::new(model, Rk4, start, hz).map_err(failed)?;
    (0..hz).for_each(|_| world.step());
    Ok(*world.current())
}

#[test]
fn both_charts_fly_the_same_second() -> Result<(), Failure> {
    for text in [AEROSONDE, X8] {
        let (plain, chart) = (flight(text, HZ, false)?, flight(text, HZ, true)?);
        let gap = plain.body + chart.body * -1.0;
        assert!(gap.position.norm() < 1e-8, "{gap:?}");
        assert!(gap.velocity.norm() < 1e-7, "{gap:?}");
        assert!(gap.angular_velocity.norm() < 1e-7, "{gap:?}");
        let moved = plain.body.position - Vec3::new(0.0, 0.0, -100.0);
        assert!((15.0..30.0).contains(&moved.norm()), "{moved:?}");
        assert_eq!(state_hash(&plain), state_hash(&flight(text, HZ, false)?));
        let finer = flight(text, 4 * HZ, true)?.body + chart.body * -1.0;
        assert!(finer.position.norm() < 1e-3, "{finer:?}");
    }
    Ok(())
}

#[test]
fn surfaces_follow_their_servos_or_their_commands() -> Result<(), Failure> {
    let deflections = Deflections {
        elevator_rad: 0.1,
        aileron_rad: 0.05,
        rudder_rad: 0.0,
    };
    let controls = ControlInputs {
        deflections,
        throttle: 0.4,
    };
    let start = flying([20.0, 0.0, 0.0], [0.0; 3], 500.0);
    // The X8's elevons take a few hundredths of a second.
    let x8 = OpenLoopWing::new(plant(X8, PropulsorChoice::default(), 1.2)?, controls);
    let at_first = x8.plant().loads(&start).ok_or("loads")?.deflections;
    assert!(at_first.elevator_rad.abs() < 1e-15);
    let mut world = World::new(x8, Rk4, start, HZ).map_err(|error| format!("{error:?}"))?;
    (0..200).for_each(|_| world.step());
    let settled = world
        .model()
        .plant()
        .loads(world.current())
        .ok_or("loads")?;
    assert!((settled.deflections.elevator_rad - 0.1).abs() < 1e-5);
    assert!((settled.deflections.aileron_rad - 0.05).abs() < 1e-5);
    // The Aerosonde's surfaces have no servos: they are where they are told to be, up to 25°.
    let direct = plant(AEROSONDE, PropulsorChoice::default(), 1.2)?;
    let told = OpenLoopWing::new(direct.clone(), controls);
    let found = told.plant().loads(&start).ok_or("loads")?.deflections;
    assert!((found.elevator_rad - 0.1).abs() < 1e-15);
    assert!((found.aileron_rad - 0.05).abs() < 1e-15);
    let mut far = direct;
    far.hold(&HeldInputs {
        duty: 0.0,
        surfaces_rad: far.mixer().surfaces(&Deflections {
            elevator_rad: 1.0,
            ..Deflections::default()
        }),
    });
    let stopped = far.loads(&start).ok_or("loads")?.deflections;
    assert!((stopped.elevator_rad - 25.0_f64.to_radians()).abs() < 1e-15);
    Ok(())
}

#[test]
fn servos_can_start_at_rest_where_the_surfaces_are() -> Result<(), Failure> {
    let plant = plant(X8, PropulsorChoice::default(), 1.2)?;
    let mut wanted = [0.0; MAX_SURFACES];
    for (slot, angle) in wanted.iter_mut().zip([0.2, 9.0]) {
        *slot = angle;
    }
    let mut state = flying([20.0, 0.0, 0.0], [0.0; 3], 500.0);
    state.servos = plant.resting_servos(&wanted);
    let [left, right, ..] = plant.surfaces_rad(&state);
    let limit = 20.0_f64.to_radians();
    assert!((left - 0.2).abs() < 1e-15 && (right - limit).abs() < 1e-15);
    let [(low, high), ..] = plant.surface_limits_rad();
    assert!((low + limit).abs() < 1e-15 && (high - limit).abs() < 1e-15);
    let direct = self::plant(AEROSONDE, PropulsorChoice::default(), 1.2)?;
    assert_eq!(direct.resting_servos(&wanted), Servos::default());
    assert_eq!(plant.settle(&state), state);
    Ok(())
}

#[test]
fn commands_reach_the_plant_at_the_next_tick() -> Result<(), Failure> {
    let plant = plant(AEROSONDE, PropulsorChoice::default(), 1.2)?;
    let mut model = OpenLoopWing::new(plant, ControlInputs::default());
    let before = state_hash(&model);
    assert!(model.plant().held().duty.abs() <= 0.0);
    let mut opened = model.plant().clone();
    opened.hold(&throttle(0.5));
    assert_ne!(state_hash(&opened), state_hash(model.plant()));
    assert!(opened.propulsor().power().is_none());
    model.command(ControlInputs {
        throttle: 0.7,
        ..ControlInputs::default()
    });
    assert_ne!(state_hash(&model), before);
    let start = flying([20.0, 0.0, 0.0], [0.0; 3], 0.0);
    let mut world = World::new(model, Rk4, start, HZ).map_err(|error| format!("{error:?}"))?;
    world.step();
    assert!((world.model().plant().held().duty - 0.7).abs() < 1e-15);
    assert!(world.model().cutoff().is_none());
    Ok(())
}

#[test]
fn the_state_and_its_tangent_are_vector_spaces() -> Result<(), Failure> {
    let plant = plant(X8, PropulsorChoice::default(), 1.2)?;
    let mut state = flying([20.0, 1.0, 2.0], [0.1, 0.2, 0.3], 500.0);
    state.servos = plant.resting_servos(&[0.1; MAX_SURFACES]);
    for servo in &mut state.servos.0 {
        servo.rate_rad_s = 2.0;
    }
    assert_eq!(state.positions() + state.velocities(), state);
    assert_eq!(state + state, state * 2.0);
    assert_eq!(state.servos.project(), state.servos);
    let rate = plant.tangent_rate(0.0, &state, &FixedWingTangent::default());
    assert_eq!(rate.positions() + rate.velocities(), rate);
    assert_eq!(rate + rate, rate * 2.0);
    assert_eq!(rate.project(), rate);
    assert_eq!(plant.retract(&state, &FixedWingTangent::default()), state);
    let mut broken = state;
    broken.body = broken.body * 0.0;
    assert!(plant.loads(&broken).is_none(), "no attitude");
    assert!(plant.rate(0.0, &broken).body.velocity.x.is_nan());
    let pushed = plant.tangent_rate(0.0, &broken, &rate);
    assert!(pushed.body.velocity.x.is_nan());
    assert_ne!(state_hash(&broken), state_hash(&state));
    Ok(())
}

// ---------------------------------------------------------------- refusals

/// The message with which the aircraft in `text` is refused.
fn refusal(text: &str, choice: PropulsorChoice) -> Result<Option<String>, Failure> {
    let airframe = airframe(text)?;
    let built = FixedWingPlant::from_airframe(&airframe, choice, air(1.2), HZ);
    Ok(built.err().map(|error| error.to_string()))
}

const NEEDS_FIXED_SUPPLY: &str =
    "a steady propeller speed needs polynomials and a supply of fixed voltage";

/// `text` without the part from `start` up to `end`.
fn without(text: &str, start: &str, end: &str) -> Result<String, Failure> {
    let (before, rest) = text.split_once(start).ok_or("the start")?;
    let (_, after) = rest.split_once(end).ok_or("the end")?;
    Ok(format!("{before}{end}{after}"))
}

#[test]
fn an_aircraft_needs_wings_a_motor_and_a_supply() -> Result<(), Failure> {
    let own = PropulsorChoice::default();
    let quadrotor = include_str!("../../../airframes/example-quadrotor.toml");
    let cases = [
        (
            quadrotor.to_owned(),
            "the airframe has no [fixed_wing] table",
        ),
        (
            swap(AEROSONDE, "motor = \"kv145\"\n", "")?,
            "the propeller has no motor to turn it",
        ),
        (
            without(AEROSONDE, "[supply]", "[fixed_wing.reference]")?,
            NEEDS_FIXED_SUPPLY,
        ),
        (
            without(X8, "[supply]", "[fixed_wing.reference]")?,
            "the airframe has no battery or supply for its motor",
        ),
    ];
    for (text, why) in cases {
        assert_eq!(refusal(&text, own)?.as_deref(), Some(why));
    }
    Ok(())
}

#[test]
fn a_model_needs_its_data() -> Result<(), Failure> {
    let own = PropulsorChoice::default();
    let choose = |speed| PropulsorChoice {
        speed: Some(speed),
        ..own
    };
    let no_inertia = refusal(AEROSONDE, choose(SpeedTier::Dynamic))?.ok_or("a refusal")?;
    assert!(no_inertia.starts_with("motor `kv145`"), "{no_inertia}");
    let bladed = PropulsorChoice {
        tier: Some(RotorTier::Bemt),
        ..own
    };
    assert!(refusal(X8, bladed)?.is_some());
    let table = swap(&tabulated()?, "blades = {", "model = \"table\"\nblades = {")?;
    let steady = refusal(&table, choose(SpeedTier::Steady))?;
    assert_eq!(steady.as_deref(), Some(NEEDS_FIXED_SUPPLY));
    assert_eq!(refusal(&table, own)?, None);
    Ok(())
}

#[test]
fn one_propeller_and_no_drag_of_its_own() -> Result<(), Failure> {
    let own = PropulsorChoice::default();
    let first = X8.find("[[rotors]]").ok_or("start")?;
    let last = X8.find("[propellers.cam14x8]").ok_or("end")?;
    let rotor = X8.get(first..last).ok_or("rotor")?;
    let second = swap(rotor, "[-0.30, 0.0, 0.0]", "[-0.30, 0.9, 0.0]")?;
    let twin = swap(X8, rotor, &format!("{rotor}{second}"))?;
    let two = "a fixed-wing aircraft needs one propeller; found 2";
    assert_eq!(refusal(&twin, own)?.as_deref(), Some(two));
    let dragging = swap(
        X8,
        "[supply]",
        "[drag]\narea = { value = [0.1, 0.1, 0.1], unit = \"m^2\", source = \"gryte\" }\n\n[supply]",
    )?;
    let twice = "a fixed-wing aircraft's drag is in its coefficients, not in [drag]";
    assert_eq!(refusal(&dragging, own)?.as_deref(), Some(twice));
    Ok(())
}
