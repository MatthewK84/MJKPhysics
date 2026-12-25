//! Flying a route ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)).
//!
//! A [`RouteSession`] starts a fixed-wing aircraft in level flight at the route's start, along its
//! first leg, and has the autopilot follow it. It takes the checkpoints and samples that
//! [`fly`](crate::scenario::fly) takes, and checks each assertion on every tick of its window.

use mjk_aero::propulsion::Bus;
use mjk_control::fixed_wing::{Autopilot, Leg, Route, RouteError, RouteStep};
use mjk_dynamics::{Rkmk4, World};
use mjk_env::G0_M_S2;
use mjk_math::{EulerAngles, Rotation};

use crate::analysis::{TrimTarget, design, design_energy, guidance, trim};
use crate::config::{Airframe, Check, ROUTE_LIMITS, RouteScenario, sea_level};
use crate::flight::fixed_wing::{
    FixedWingPlant, FixedWingState, PropulsorChoice, WingFlight, WingMode, motion, wing_state,
};
use crate::scenario::{Flown, FlyError, Observer, ROTORS, TICK_S};
use crate::snapshot::{Moment, Snapshot, check_finite, snapshot, turn};
use crate::telemetry::{Telemetry, wing_telemetry};
use crate::validation::determinism::PHYSICS_HZ;

/// A turn on the map.
type Turn = Rotation<mjk_math::World, mjk_math::World>;

/// A route in flight, advanced a few ticks at a time.
pub struct RouteSession {
    world: World<WingFlight, Rkmk4>,
    ticks: u64,
    airspeed_m_s: f64,
    observer: Observer,
    /// How far the propeller has turned, in the first place, as in a scenario's session.
    rotor_angles_rad: [f64; ROTORS],
}

/// `value` for the propeller; the vehicle has no other rotor.
const fn propeller(value: f64) -> [f64; ROTORS] {
    [value, 0.0, 0.0, 0.0]
}

/// The aircraft of `plant` in level flight at the start of `scenario`, moving along its first leg.
fn start(plant: &FixedWingPlant, scenario: &RouteScenario) -> Result<FixedWingState, FlyError> {
    let level = TrimTarget {
        airspeed_m_s: scenario.airspeed_m_s,
        climb_rad: 0.0,
        turn_radius_m: None,
    };
    let mut state = trim(plant, level).map_err(FlyError::State)?.state;
    let course = scenario.route.legs().first().map(Leg::start_course_rad);
    if let Some(mut body) = state.body.to_state() {
        // An aircraft that slips does not move where its nose points.
        let moving = libm::atan2(body.velocity_m_s.y, body.velocity_m_s.x);
        let turn = Turn::from_euler(EulerAngles {
            yaw_rad: course.unwrap_or(0.0) - moving,
            pitch_rad: 0.0,
            roll_rad: 0.0,
        });
        body.position_m = scenario.start_m;
        body.velocity_m_s = turn.rotate(body.velocity_m_s);
        body.q_wb = turn * body.q_wb;
        state.body = body.into();
    }
    Ok(state)
}

/// Refuses a route with an airspeed at which `plant` cannot fly level.
fn check_airspeeds(plant: &FixedWingPlant, route: &Route) -> Result<(), FlyError> {
    for airspeed_m_s in route.legs().iter().map(Leg::airspeed_m_s) {
        let level = TrimTarget {
            airspeed_m_s,
            climb_rad: 0.0,
            turn_radius_m: None,
        };
        trim(plant, level).map_err(FlyError::State)?;
    }
    Ok(())
}

impl RouteSession {
    /// `scenario` with `airframe` at tick 0, in still sea-level air.
    ///
    /// # Errors
    ///
    /// [`FlyError::Aircraft`] if the airframe is not a fixed-wing aircraft that can be built, and
    /// [`FlyError::State`] if it cannot fly level at one of the route's airspeeds.
    pub fn new(scenario: &RouteScenario, airframe: &Airframe) -> Result<Self, FlyError> {
        let choice = PropulsorChoice::default();
        let plant = FixedWingPlant::from_airframe(airframe, choice, sea_level(), PHYSICS_HZ)
            .map_err(FlyError::Aircraft)?;
        check_airspeeds(&plant, &scenario.route)?;
        let first = start(&plant, scenario)?;
        let gains = design(&plant, scenario.airspeed_m_s).map_err(FlyError::State)?;
        let energy = design_energy(&plant, scenario.airspeed_m_s).map_err(FlyError::State)?;
        let autopilot = Autopilot::new(scenario.route.clone(), guidance(G0_M_S2), energy);
        let mode = WingMode::Route(Box::new(autopilot));
        let model = WingFlight::new(plant, gains, mode, PHYSICS_HZ)?;
        let mut session = Self {
            world: World::new(model, Rkmk4, first, PHYSICS_HZ)?,
            ticks: scenario.ticks,
            airspeed_m_s: scenario.airspeed_m_s,
            observer: Observer::new(scenario.ticks, &scenario.assertions)?,
            rotor_angles_rad: [0.0; ROTORS],
        };
        session.observe()?;
        Ok(session)
    }

    /// Advances by `ticks`, or by as many as are left, and returns how many were flown. Allocates
    /// nothing.
    ///
    /// # Errors
    ///
    /// [`FlyError::State`] with an [`EngineError::Numerical`](mjk_core::EngineError::Numerical)
    /// naming the first field of the [`RouteSession::snapshot`] that is not finite. The session
    /// stays at that tick, and every later call gives the same error.
    pub fn step(&mut self, ticks: u32) -> Result<u32, FlyError> {
        check_finite(&self.snapshot()).map_err(FlyError::State)?;
        for flown in 0..ticks {
            if self.finished() {
                return Ok(flown);
            }
            self.tick_once()?;
            check_finite(&self.snapshot()).map_err(FlyError::State)?;
        }
        Ok(ticks)
    }

    /// One tick, and what is recorded after it.
    fn tick_once(&mut self) -> Result<(), FlyError> {
        let before = self.rotor_speeds_rad_s();
        self.world.step();
        let after = self.rotor_speeds_rad_s();
        turn(&mut self.rotor_angles_rad, before, after, TICK_S);
        self.observe()
    }

    fn rotor_speeds_rad_s(&self) -> [f64; ROTORS] {
        let plant = self.world.model().plant();
        propeller(plant.propeller_speed_rad_s(self.world.current()))
    }

    /// The state now, the throttle held over the last tick, how far the propeller has turned and
    /// where the control surfaces are.
    #[must_use]
    pub fn snapshot(&self) -> Snapshot {
        let state = self.world.current();
        let plant = self.world.model().plant();
        let no_bus = Bus {
            voltage_v: f64::NAN,
            current_a: f64::NAN,
        };
        snapshot(&Moment {
            time_s: self.time_s(),
            body: &state.body,
            rotor_speeds_rad_s: self.rotor_speeds_rad_s(),
            commands: propeller(plant.held().duty),
            bus: plant.bus(state).unwrap_or(no_bus),
            charge_drawn_a_s: state.power.battery.charge_drawn_a_s,
            rotor_angles_rad: self.rotor_angles_rad,
            surfaces_rad: plant.surfaces_rad(state),
        })
    }

    /// What the instruments show now, computed when asked for.
    #[must_use]
    pub fn telemetry(&self) -> Telemetry {
        let started = self.tick() > 0;
        wing_telemetry(self.world.model(), self.world.current(), started)
    }

    /// The fingerprint of the state now.
    #[must_use]
    pub fn state_hash(&self) -> u64 {
        self.world.state_hash()
    }

    /// Leaves the route, for a circle about the route's start, or wherever `step` says, from the
    /// autopilot's next tick on.
    ///
    /// # Errors
    ///
    /// A [`RouteError`] for a circle that cannot be flown.
    pub fn loiter(&mut self, step: RouteStep) -> Result<(), RouteError> {
        let here = self.world.current().body.position;
        let route = Route::loiter(here, step, self.airspeed_m_s, &ROUTE_LIMITS)?;
        if let Some(autopilot) = self.world.model_mut().autopilot_mut() {
            autopilot.fly(route);
        }
        Ok(())
    }

    /// The aircraft and its controller.
    #[must_use]
    pub const fn flight(&self) -> &WingFlight {
        self.world.model()
    }

    /// The state now.
    #[must_use]
    pub const fn state(&self) -> &FixedWingState {
        self.world.current()
    }

    /// The ticks flown.
    #[must_use]
    pub const fn tick(&self) -> u64 {
        self.world.clock().tick()
    }

    /// The time flown, s.
    #[must_use]
    pub fn time_s(&self) -> f64 {
        self.world.clock().time_s()
    }

    /// True at the scenario's end.
    #[must_use]
    pub const fn finished(&self) -> bool {
        self.tick() >= self.ticks
    }

    /// The flight so far, as recorded.
    #[must_use]
    pub fn flown(&self) -> Flown {
        self.observer.flown(self.tick(), self.state_hash())
    }

    fn observe(&mut self) -> Result<(), FlyError> {
        self.world.checkpoint(self.observer.checkpoints_mut())?;
        let clock = self.world.clock();
        let (flight, state) = (self.world.model(), self.world.current());
        self.observer
            .observe(clock.tick(), clock.time_s(), &state.body, |check| {
                measure(check, flight, state).unwrap_or(f64::INFINITY)
            })
    }
}

/// The value `check` limits, in its unit; none if the state is not finite or a route has no such
/// check.
fn measure(check: Check, flight: &WingFlight, state: &FixedWingState) -> Option<f64> {
    let autopilot = flight.autopilot()?;
    let errors = autopilot.errors(&motion(state));
    let value = match check {
        Check::CrossTrack { .. } => errors.right_m,
        Check::Height { .. } => errors.above_m,
        Check::Airspeed { .. } => {
            let now = wing_state(flight.plant(), state)?.airspeed_m_s;
            now - autopilot.follower().leg()?.airspeed_m_s()
        }
        Check::Tracking { .. } | Check::Tilt { .. } | Check::Position { .. } => return None,
    };
    value.is_finite().then_some(value.abs())
}

/// Flies `scenario` with `airframe` from start to end. A state that is not finite does not stop the
/// run: it fails the assertions instead.
///
/// # Errors
///
/// As [`RouteSession::new`].
pub fn fly_route(scenario: &RouteScenario, airframe: &Airframe) -> Result<Flown, FlyError> {
    let mut session = RouteSession::new(scenario, airframe)?;
    for _ in 0..scenario.ticks {
        session.tick_once()?;
    }
    Ok(session.flown())
}
