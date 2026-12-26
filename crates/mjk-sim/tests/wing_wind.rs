//! Fixed-wing aircraft in wind (#54): the air's motion and turning reach the wings, the propeller
//! and the instruments; a wind that is the same everywhere only carries the flight along; and the
//! autopilot holds its route and airspeed across a wind, the test left over from #49.

use mjk_aero::fixed_wing::Deflections;
use mjk_dynamics::{Rkmk4, World as Simulation};
use mjk_env::wind::{Profile, SteadyWind, WindField, WindSample};
use mjk_math::{EulerAngles, Rotation, Vec3, World};
use mjk_sim::analysis::{TrimTarget, trim};
use mjk_sim::config::{load_airframe, load_route, sea_level};
use mjk_sim::flight::fixed_wing::{
    ControlInputs, FixedWingPlant, FixedWingState, OpenLoopWing, PropulsorChoice, motion,
    wing_state,
};
use mjk_sim::log::Channel;
use mjk_sim::route::{RouteSession, fly_route};
use mjk_sim::scenario::FlyError;
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const CROSSWIND: &str = include_str!("../../../scenarios/fixed-wing/x8-crosswind.toml");
const HZ: u32 = 1000;

type Failure = Box<dyn std::error::Error>;

fn plant(text: &str) -> Result<FixedWingPlant, Failure> {
    let airframe = load_airframe("test.toml", text)?.airframe;
    let choice = PropulsorChoice::default();
    Ok(FixedWingPlant::from_airframe(
        &airframe,
        choice,
        sea_level(),
        HZ,
    )?)
}

/// A wind of `speed_m_s` from `from_deg`, the same at every height.
fn uniform(speed_m_s: f64, from_deg: f64) -> Result<SteadyWind, Failure> {
    let from_rad = from_deg.to_radians();
    Ok(SteadyWind::new(
        speed_m_s,
        from_rad,
        10.0,
        Profile::Uniform,
    )?)
}

/// `text`'s aircraft in level flight, then banked, slipping and turning.
fn unsteady(plant: &FixedWingPlant, airspeed_m_s: f64) -> Result<FixedWingState, Failure> {
    let level = TrimTarget {
        airspeed_m_s,
        climb_rad: 0.0,
        turn_radius_m: None,
    };
    let mut state = trim(plant, level)?.state;
    let mut body = state.body.to_state().ok_or("a state")?;
    body.q_wb = Rotation::from_euler(EulerAngles {
        yaw_rad: 0.1,
        pitch_rad: 0.05,
        roll_rad: 0.2,
    });
    body.omega_rad_s = Vec3::new(0.3, 0.1, -0.2);
    state.body = body.into();
    Ok(state)
}

/// `state` moving `velocity_m_s` faster over the ground.
fn carried(state: &FixedWingState, velocity_m_s: Vec3<World>) -> FixedWingState {
    let mut moved = *state;
    moved.body.velocity += velocity_m_s;
    moved
}

/// An aircraft carried along by the wind has the loads, the propeller's speed and the airspeed of
/// one in still air, whichever model its propeller uses.
#[test]
fn an_aircraft_carried_by_the_wind_feels_still_air() -> Result<(), Failure> {
    let wind = WindSample::steady(uniform(9.0, 250.0)?, 100.0);
    for (text, airspeed) in [(AEROSONDE, 25.0), (X8, 18.0)] {
        let still = plant(text)?;
        let mut blown = still.clone();
        blown.set_wind(wind);
        assert_eq!((still.wind(), blown.wind()), (None, Some(&wind)));
        let state = unsteady(&still, airspeed)?;
        let moved = carried(&state, wind.at(Vec3::zero()));
        let wanted = still.loads(&state).ok_or("loads")?;
        let found = blown.loads(&moved).ok_or("loads")?;
        assert!((found.total.force_w - wanted.total.force_w).norm() < 1e-10);
        assert!((found.total.moment_b - wanted.total.moment_b).norm() < 1e-10);
        let speeds =
            [(&still, &state), (&blown, &moved)].map(|(own, y)| own.propeller_speed_rad_s(y));
        let [one, other] = speeds;
        assert!((one - other).abs() < 1e-9 * one, "{speeds:?}");
        let headed = blown.propeller_speed_rad_s(&state);
        assert!(text == X8 || (headed - one).abs() > 1.0, "{headed} rad/s");
    }
    Ok(())
}

/// Air that turns with the aircraft takes the damping away: the wings feel the difference of the
/// two rotations, Eq. (FWP-10).
#[test]
fn the_wings_feel_their_turning_through_the_air() -> Result<(), Failure> {
    let still = plant(AEROSONDE)?;
    let state = unsteady(&still, 25.0)?;
    let body = state.body.to_state().ok_or("a state")?;
    let air_b = Vec3::new(0.5, -0.2, 0.1);
    let mut wind = WindSample::calm();
    wind.rotation_rad_s = body.q_wb.rotate(air_b);
    let mut blown = still.clone();
    blown.set_wind(wind);
    let mut slower = state;
    slower.body.angular_velocity = body.omega_rad_s - air_b;
    let wanted = still.loads(&slower).ok_or("loads")?.aero;
    let found = blown.loads(&state).ok_or("loads")?.aero;
    assert!((found.moment_b - wanted.moment_b).norm() < 1e-10);
    assert!((found.force_b - wanted.force_b).norm() < 1e-10);
    let calm = still.loads(&state).ok_or("loads")?.aero;
    assert!((found.moment_b - calm.moment_b).norm() > 0.1);
    Ok(())
}

/// Five seconds of an unsteady flight with its controls held: in a wind that is the same
/// everywhere, it is still air's flight carried along.
#[test]
fn a_uniform_wind_only_carries_the_flight() -> Result<(), Failure> {
    let still = plant(AEROSONDE)?;
    let steady = uniform(7.0, 130.0)?;
    let carried_m_s = steady.velocity_m_s(100.0);
    let state = unsteady(&still, 25.0)?;
    let mut blown = still.clone();
    blown.set_wind(WindSample::steady(steady, 100.0));
    let controls = ControlInputs {
        deflections: Deflections {
            elevator_rad: -0.05,
            aileron_rad: 0.01,
            rudder_rad: 0.0,
        },
        throttle: 0.6,
    };
    let fly = |own: FixedWingPlant, y: FixedWingState| -> Result<FixedWingState, Failure> {
        let mut world = Simulation::new(OpenLoopWing::new(own, controls), Rkmk4, y, HZ)
            .map_err(|error| error.to_string())?;
        (0..5000).for_each(|_| world.step());
        Ok(*world.current())
    };
    let alone = fly(still, state)?.body;
    let drifted = fly(blown, carried(&state, carried_m_s))?.body;
    assert!((drifted.position - alone.position - carried_m_s * 5.0).norm() < 1e-8);
    assert!((drifted.velocity - alone.velocity - carried_m_s).norm() < 1e-9);
    assert!((drifted.angular_velocity - alone.angular_velocity).norm() < 1e-10);
    Ok(())
}

/// A route file north from the start and round a circle there, with `wind`.
fn northward(wind: &str) -> String {
    format!(
        "schema_version = 1\nkind = \"route\"\nname = \"test\"\nairframe = \"a.toml\"\n\
         duration_s = 200.0\nstart_m = [0.0, 0.0, -100.0]\nairspeed_m_s = 18.0\n\
         [[route]]\nwaypoint = {{ position_m = [1200.0, 0.0, -100.0] }}\n\
         [[route]]\nloiter = {{ center_m = [1400.0, 200.0, -100.0], radius_m = 150.0 }}\n{wind}"
    )
}

fn session(text: &str) -> Result<RouteSession, FlyError> {
    let route = load_route("route.toml", text).map_err(FlyError::State)?;
    let loaded = load_airframe("a.toml", X8).map_err(FlyError::State)?;
    RouteSession::new(&route, &loaded.airframe)
}

/// The number called `name` that the instruments show.
fn shown(session: &RouteSession, name: &str) -> f64 {
    let telemetry = session.telemetry();
    let named = |(channel, _): &(Channel, &f64)| channel.name == name;
    let mut fields = TELEMETRY_FIELDS.into_iter().zip(telemetry.iter());
    fields.find(named).map_or(f64::NAN, |(_, value)| *value)
}

/// The largest distance beside its leg and largest error of airspeed over the next `seconds`, m
/// and m/s.
fn worst(flight: &mut RouteSession, seconds: u32) -> Result<(f64, f64), Failure> {
    let (mut aside, mut off) = (0.0_f64, 0.0_f64);
    for _ in 0..10 * seconds {
        flight.step(100)?;
        let autopilot = flight.flight().autopilot().ok_or("an autopilot")?;
        aside = aside.max(autopilot.errors(&motion(flight.state())).right_m.abs());
        let now = wing_state(flight.flight().plant(), flight.state()).ok_or("a state")?;
        off = off.max((now.airspeed_m_s - 18.0).abs());
    }
    Ok((aside, off))
}

/// How far the aircraft is to the right of its leg, m.
fn right_m(flight: &RouteSession) -> Result<f64, Failure> {
    let autopilot = flight.flight().autopilot().ok_or("an autopilot")?;
    Ok(autopilot.errors(&motion(flight.state())).right_m)
}

/// The sideslip, rad.
fn slip_rad(flight: &RouteSession) -> Result<f64, Failure> {
    let now = wing_state(flight.flight().plant(), flight.state());
    Ok(now.ok_or("a state")?.beta_rad)
}

/// Across 8 m/s from the west, the X8 starts and stays where it would in still air, 0.4 m beside
/// its line as it is lopsided, with its nose turned sin⁻¹(8/18) into the wind, no more slip and
/// its airspeed held. On the circle, where the wind comes from every side in turn, it stays within
/// a few meters.
#[test]
fn the_autopilot_crabs_along_its_line_in_a_steady_crosswind() -> Result<(), Failure> {
    let mut flight = session(&northward("[wind]\nspeed_m_s = 8.0\nfrom_deg = 270.0\n"))?;
    let mut calm = session(&northward(""))?;
    let (aside, off) = worst(&mut flight, 40)?;
    let (aside_calm, _) = worst(&mut calm, 40)?;
    assert!(
        (aside - aside_calm).abs() < 0.02,
        "{aside} m for {aside_calm} m"
    );
    assert!((right_m(&flight)? - right_m(&calm)?).abs() < 1e-4);
    assert!(off < 0.02, "{off} m/s of airspeed");
    let crab_rad = libm::asin(8.0 / 18.0);
    let turned_rad = shown(&flight, "yaw") - shown(&calm, "yaw");
    assert!((turned_rad + crab_rad).abs() < 1e-3, "{turned_rad} rad");
    let over_ground = 18.0 * libm::cos(crab_rad);
    assert!((shown(&flight, "ground_speed") - over_ground).abs() < 0.01);
    assert!((shown(&flight, "airspeed") - 18.0).abs() < 0.01);
    assert!((slip_rad(&flight)? - slip_rad(&calm)?).abs() < 1e-5);
    flight.step(80_000)?;
    let (circling, varying) = worst(&mut flight, 60)?;
    assert!(circling < 8.0, "{circling} m beside the circle");
    assert!(varying < 1.0, "{varying} m/s of airspeed");
    Ok(())
}

/// On a leg toward the northeast, in a wind that is neither along nor across it, the aircraft
/// starts moving along the leg.
#[test]
fn a_flight_starts_along_its_leg_whichever_way_the_wind_blows() -> Result<(), Failure> {
    let leg = northward("[wind]\nspeed_m_s = 8.0\nfrom_deg = 290.0\n")
        .replace("[1200.0, 0.0,", "[600.0, 1000.0,");
    let flight = session(&leg)?;
    let velocity = flight.state().body.velocity;
    let across = velocity.x * 1000.0 - velocity.y * 600.0;
    assert!(across.abs() < 1e-9 * 1000.0, "{velocity:?}");
    assert!(velocity.x > 0.0 && velocity.y > 0.0, "{velocity:?}");
    assert!((shown(&flight, "airspeed") - 18.0).abs() < 1e-9);
    Ok(())
}

/// A headwind and a tailwind change the speed over the ground only.
#[test]
fn a_wind_along_the_route_changes_the_ground_speed_only() -> Result<(), Failure> {
    let mut calm = session(&northward(""))?;
    let still = worst(&mut calm, 30)?;
    for (from_deg, over_ground) in [(0.0, 12.0), (180.0, 24.0)] {
        let wind = format!("[wind]\nspeed_m_s = 6.0\nfrom_deg = {from_deg:?}\n");
        let mut flight = session(&northward(&wind))?;
        assert!((shown(&flight, "ground_speed") - over_ground).abs() < 1e-9);
        let (aside, off) = worst(&mut flight, 30)?;
        assert!((aside - still.0).abs() < 1e-3, "{aside} m for {still:?}");
        assert!((off - still.1).abs() < 1e-3, "{off} m/s for {still:?}");
        assert!((shown(&flight, "ground_speed") - over_ground).abs() < 0.01);
    }
    Ok(())
}

/// The aircraft could make no way against a wind as fast as it flies.
#[test]
fn a_wind_as_fast_as_the_aircraft_is_refused() {
    let wind = |speed: &str| northward(&format!("[wind]\nspeed_m_s = {speed}\nfrom_deg = 0.0\n"));
    assert!(session(&wind("17.9")).is_ok());
    let refused = session(&wind("18.0")).err().map(|error| error.to_string());
    let expected = "a wind of 18.0 m/s at the start is not slower than the aircraft's 18.0 m/s";
    assert_eq!(refused.as_deref(), Some(expected));
}

/// Turbulence stirs the flight, repeats with its seed and counts in the fingerprint.
#[test]
fn turbulence_repeats_with_its_seed() -> Result<(), Failure> {
    let table =
        "[wind]\nspeed_m_s = 6.0\nfrom_deg = 270.0\nturbulence = { spectrum = \"dryden\" }\n";
    let hash = |text: &str| -> Result<u64, Failure> {
        let mut flight = session(text)?;
        flight.step(2000)?;
        Ok(flight.state_hash())
    };
    let text = northward(table);
    let once = hash(&text)?;
    assert_eq!(once, hash(&text)?);
    assert_ne!(once, hash(&format!("seed = 3\n{text}"))?);
    let steady = northward("[wind]\nspeed_m_s = 6.0\nfrom_deg = 270.0\n");
    let still = "turbulence = { spectrum = \"dryden\", w20_m_s = 0.0 }\n";
    assert_ne!(hash(&steady)?, hash(&format!("{steady}{still}"))?);
    let mut flight = session(&text)?;
    let (aside, off) = worst(&mut flight, 40)?;
    assert!((0.05..5.0).contains(&aside), "{aside} m");
    assert!((0.1..3.0).contains(&off), "{off} m/s");
    Ok(())
}

/// The wind the flight holds is the field's at the aircraft's height.
#[test]
fn the_wind_is_found_at_the_aircrafts_height() -> Result<(), Failure> {
    let table =
        "[wind]\nspeed_m_s = 4.0\nfrom_deg = 270.0\nprofile = { power = { exponent = 0.5 } }\n";
    let mut flight = session(&northward(table))?;
    let steady = SteadyWind::new(
        4.0,
        1.5 * core::f64::consts::PI,
        10.0,
        Profile::Power { exponent: 0.5 },
    )?;
    let mut field = WindField::new(steady, None, Vec::new(), 1e-3);
    let started = flight.flight().plant().wind().copied().ok_or("wind")?;
    assert_eq!(started, WindSample::steady(steady, 100.0));
    flight.step(1500)?;
    let before = flight.state().body;
    flight.step(1)?;
    let wanted = field.step(1.5, -before.position.z, before.velocity);
    assert_eq!(flight.flight().plant().wind(), Some(&wanted));
    Ok(())
}

#[test]
fn the_crosswind_example_passes_its_assertions() -> Result<(), Failure> {
    let route = load_route("x8-crosswind.toml", CROSSWIND)?;
    let run = fly_route(&route, &load_airframe("x8.toml", X8)?.airframe)?;
    assert_eq!(run.verdicts.len(), 4);
    for verdict in &run.verdicts {
        assert!(verdict.passed(), "{verdict}");
    }
    Ok(())
}
