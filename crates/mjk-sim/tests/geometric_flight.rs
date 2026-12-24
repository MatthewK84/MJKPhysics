//! The example quadrotor under the geometric controller (#27): chosen by its airframe file's
//! kind with its gains, or passed in; it refuses the pilot's modes; it holds its hover, flies a
//! mission and recovers from a knock past a quarter turn.

use mjk_aero::rotor::RotorTier;
use mjk_control::multirotor::{
    Cascade, Gains, Geometric, GeometricGains, Mission, Mode, Setpoint, Waypoint,
};
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState, Rkmk4, World};
use mjk_math::{Body, EulerAngles, Rotation, Vec3};
use mjk_sim::config::{GEOMETRIC_SE3, sea_level};
use mjk_sim::flight::vehicle::{
    Flight, FlightController, FlightError, controller_for, geometric_gains_for,
};
use mjk_sim::validation::flight_control::{ALTITUDE_M, PHYSICS_HZ, example};

type Failure = Box<dyn std::error::Error>;
type Flown = World<Flight<4>, Rkmk4>;

fn start() -> Vec3<mjk_math::World> {
    Vec3::new(0.0, 0.0, -ALTITUDE_M)
}

fn hold() -> Mode {
    Mode::Hold(Setpoint::Position {
        position_m: start(),
        yaw_rad: 0.0,
    })
}

fn geometric() -> FlightController {
    FlightController::Geometric(Geometric::new(GeometricGains::default()))
}

fn flying(mode: Mode, attitude: Rotation<mjk_math::World, Body>) -> Result<Flown, Failure> {
    let airframe = example()?;
    let tier = Some(RotorTier::Coefficients);
    let mut vehicle =
        Flight::with_controller(&airframe, geometric(), tier, sea_level(), PHYSICS_HZ, mode)?;
    let mut begin = vehicle.hover_at(start())?;
    begin.body = RigidBodyCoordinates::from(RigidBodyState::at_rest(start(), attitude));
    World::new(vehicle, Rkmk4, begin, PHYSICS_HZ).map_err(|error| format!("{error:?}").into())
}

fn state(flown: &Flown) -> Result<RigidBodyState, Failure> {
    Ok(flown.current().body.to_state().ok_or("a finite state")?)
}

fn run(flown: &mut Flown, ticks: u32) {
    for _ in 0..ticks {
        flown.step();
    }
}

#[test]
fn the_airframe_files_kind_chooses_the_controller_and_its_gains() -> Result<(), Failure> {
    let mut airframe = example()?;
    assert_eq!(
        controller_for(&airframe)?,
        FlightController::Cascade(Cascade::new(mjk_sim::flight::vehicle::gains_for(
            &airframe
        )?))
    );
    assert!(matches!(
        geometric_gains_for(&airframe),
        Err(FlightError::Controller { .. })
    ));
    let table = airframe.controller.as_mut().ok_or("a controller")?;
    table.kind = GEOMETRIC_SE3.to_owned();
    table.gains.clear();
    table.gains.insert("rate_k".to_owned(), 15.0);
    let gains = GeometricGains {
        rate_k: 15.0,
        ..GeometricGains::default()
    };
    assert_eq!(geometric_gains_for(&airframe)?, gains);
    let chosen = controller_for(&airframe)?;
    assert_eq!(chosen.geometric().map(Geometric::gains), Some(&gains));
    assert!(chosen.cascade().is_none());
    let misnamed = airframe.controller.as_mut().ok_or("a controller")?;
    misnamed.gains.insert("attitude_p".to_owned(), 1.0);
    assert!(matches!(
        controller_for(&airframe),
        Err(FlightError::Gain(_))
    ));
    airframe.controller = None;
    assert_eq!(geometric_gains_for(&airframe)?, GeometricGains::default());
    assert_eq!(
        controller_for(&airframe)?,
        FlightController::Cascade(Cascade::new(Gains::default()))
    );
    Ok(())
}

#[test]
fn the_pilots_modes_are_refused_and_the_mode_before_kept() -> Result<(), Failure> {
    let airframe = example()?;
    let angle = Mode::Hold(Setpoint::Angle {
        roll_rad: 0.0,
        pitch_rad: 0.0,
        yaw_rate_rad_s: 0.0,
        thrust_n: 10.0,
    });
    let refused = Flight::<4>::with_controller(
        &airframe,
        geometric(),
        None,
        sea_level(),
        1000,
        angle.clone(),
    );
    assert_eq!(refused.err(), Some(FlightError::Mode));
    let mut flight =
        Flight::<4>::with_controller(&airframe, geometric(), None, sea_level(), 1000, hold())?;
    assert_eq!(flight.set_mode(angle), Err(FlightError::Mode));
    assert_eq!(flight.mode(), &hold());
    let mission = Mission::new(vec![Waypoint {
        position_m: start(),
        yaw_rad: 0.0,
        acceptance_m: 0.1,
    }])
    .ok_or("a mission")?;
    flight.set_mode(Mode::Mission(mission))?;
    assert!(matches!(flight.mode(), Mode::Mission(_)));
    let message = FlightError::Mode.to_string();
    assert!(
        message.contains("acro, angle, altitude hold and a pilot need"),
        "{message}"
    );
    assert!(message.contains("`cascaded-pid`"), "{message}");
    let other = FlightError::Controller {
        kind: "lqr".to_owned(),
    }
    .to_string();
    assert!(
        other.contains("`lqr`") && other.contains("`geometric-se3`"),
        "{other}"
    );
    Ok(())
}

#[test]
fn it_holds_its_hover() -> Result<(), Failure> {
    let mut flown = flying(hold(), Rotation::identity())?;
    run(&mut flown, 2000);
    let now = state(&flown)?;
    assert!((now.position_m - start()).norm() < 1e-3, "{now:?}");
    assert!(flown.model().refused().is_none());
    let setpoint = flown
        .model()
        .controller()
        .geometric()
        .and_then(Geometric::attitude_setpoint)
        .ok_or("an attitude setpoint")?;
    assert!(setpoint.to_euler().roll_rad.abs() < 1e-3);
    Ok(())
}

#[test]
fn it_flies_a_mission_to_its_last_waypoint() -> Result<(), Failure> {
    let point = |north: f64, east: f64| Waypoint {
        position_m: Vec3::new(north, east, -ALTITUDE_M),
        yaw_rad: 0.0,
        acceptance_m: 0.2,
    };
    let mission = Mission::new(vec![point(2.0, 0.0), point(2.0, 2.0)]).ok_or("a mission")?;
    let mut flown = flying(Mode::Mission(mission), Rotation::identity())?;
    run(&mut flown, 6000);
    let finished = matches!(flown.model().mode(), Mode::Mission(flying) if flying.finished());
    assert!(finished, "{:?}", flown.model().mode());
    let now = state(&flown)?;
    assert!(
        (now.position_m - point(2.0, 2.0).position_m).norm() < 0.05,
        "{now:?}"
    );
    Ok(())
}

#[test]
fn it_recovers_from_a_knock_past_a_quarter_turn() -> Result<(), Failure> {
    let knocked = Rotation::from_euler(EulerAngles {
        yaw_rad: 0.0,
        pitch_rad: 0.0,
        roll_rad: 0.0,
    })
    .plus(Vec3::new(0.0, 120.0_f64.to_radians(), 0.0));
    let mut flown = flying(hold(), knocked)?;
    run(&mut flown, 5000);
    let now = state(&flown)?;
    let down = now.q_wb.rotate(Vec3::<Body>::new(0.0, 0.0, 1.0));
    assert!(down.z > libm::cos(2.0_f64.to_radians()), "{now:?}");
    assert!((now.position_m - start()).norm() < 0.1, "{now:?}");
    Ok(())
}

#[test]
fn a_velocity_is_flown_from_where_the_vehicle_is() -> Result<(), Failure> {
    let north = Mode::Hold(Setpoint::Velocity {
        velocity_m_s: Vec3::new(2.0, 0.0, 0.0),
        yaw_rad: 0.0,
    });
    let mut flown = flying(north, Rotation::identity())?;
    run(&mut flown, 3000);
    let now = state(&flown)?;
    assert!(
        (now.velocity_m_s - Vec3::new(2.0, 0.0, 0.0)).norm() < 0.05,
        "{now:?}"
    );
    assert!((now.position_m.z - start().z).abs() < 0.05, "{now:?}");
    Ok(())
}
