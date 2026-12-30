//! Flying a route ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)).
//!
//! A [`RouteSession`] starts a fixed-wing aircraft in level flight at the route's start, along its
//! first leg, and has the autopilot follow it. It takes the checkpoints and samples that
//! [`fly`](crate::scenario::fly) takes, and checks each assertion on every tick of its window.

use mjk_aero::propulsion::{Bus, PowerState};
use mjk_control::fixed_wing::{Autopilot, Leg, Route, RouteError, RouteStep};
use mjk_dynamics::{InputLog, Replay, RigidBodyState, Rkmk4, World};
use mjk_env::G0_M_S2;
use mjk_math::{EulerAngles, Rotation, Vec3};

use crate::analysis::{TrimTarget, design, design_energy, guidance, trim};
use crate::autopilot::{Actuators, Input, record_outputs};
use crate::config::{Airframe, Check, ROUTE_LIMITS, RouteScenario, sea_level};
use crate::flight::Craft;
use crate::flight::contacts::{Contacts, Surroundings};
use crate::flight::fixed_wing::{
    FixedWingPlant, FixedWingState, PropulsorChoice, WingFlight, WingMode, motion, wing_state,
};
use crate::flight::launch::Launcher;
use crate::flight::sensing::{Readings, Sensing};
use crate::loading::{Carriers, Loading, wing_loading};
use crate::scenario::{Flown, FlyError, Observer, ROTORS, TICK_S, sensing};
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
    /// What an autopilot outside the engine has given, by the tick it takes effect at.
    inputs: InputLog<Input>,
    /// How far the propeller has turned, in the first place, as in a scenario's session.
    rotor_angles_rad: [f64; ROTORS],
}

/// `value` for the propeller; the vehicle has no other rotor.
const fn propeller(value: f64) -> [f64; ROTORS] {
    [value, 0.0, 0.0, 0.0]
}

/// The steady wind at the start of `scenario`.
///
/// # Errors
///
/// [`FlyError::Outblown`] if it is not slower than the aircraft.
fn wind_at_start(scenario: &RouteScenario) -> Result<Vec3<mjk_math::World>, FlyError> {
    let steady = scenario.wind.as_ref().map(|wind| wind.steady);
    let wind = steady.map_or(Vec3::zero(), |steady| {
        steady.velocity_m_s(-scenario.start_m.z)
    });
    let airspeed_m_s = scenario.airspeed_m_s;
    if wind.norm() < airspeed_m_s {
        return Ok(wind);
    }
    Err(FlyError::Outblown {
        wind_m_s: wind.norm(),
        airspeed_m_s,
    })
}

/// The heading through the air, rad, that moves an aircraft at `airspeed_m_s` along `course_rad`
/// over the ground in `wind`, Eq. (FWC-22): it points into the wind by as much as the wind would
/// carry it aside.
fn heading_rad(course_rad: f64, airspeed_m_s: f64, wind: Vec3<mjk_math::World>) -> f64 {
    let aside = wind.y * libm::cos(course_rad) - wind.x * libm::sin(course_rad);
    course_rad - libm::asin(aside / airspeed_m_s)
}

/// The aircraft of `plant` in level flight through the air at the start of `scenario`, moving over
/// the ground along its first leg.
fn start(plant: &FixedWingPlant, scenario: &RouteScenario) -> Result<FixedWingState, FlyError> {
    let level = TrimTarget {
        airspeed_m_s: scenario.airspeed_m_s,
        climb_rad: 0.0,
        turn_radius_m: None,
    };
    let wind = wind_at_start(scenario)?;
    let mut state = trim(plant, level).map_err(FlyError::State)?.state;
    let first = scenario.route.legs().first();
    let course = first.map_or(0.0, Leg::start_course_rad);
    let heading = heading_rad(course, scenario.airspeed_m_s, wind);
    if let Some(mut body) = state.body.to_state() {
        // An aircraft that slips does not move where its nose points.
        let moving = libm::atan2(body.velocity_m_s.y, body.velocity_m_s.x);
        let turn = Turn::from_euler(EulerAngles {
            yaw_rad: heading - moving,
            pitch_rad: 0.0,
            roll_rad: 0.0,
        });
        body.position_m = scenario.start_m;
        body.velocity_m_s = turn.rotate(body.velocity_m_s) + wind;
        body.q_wb = turn * body.q_wb;
        state.body = body.into();
    }
    Ok(state)
}

/// Puts the aircraft of `flight`, which `first` has in level flight, into the launcher of
/// `scenario`, if it has one: at rest at the start, with its motor stopped and its nose as far above
/// the line it leaves along as it is above its path in level flight.
fn load(flight: &mut WingFlight, scenario: &RouteScenario, first: &mut FixedWingState) {
    let Some((launch, flying)) = scenario.launch.zip(first.body.to_state()) else {
        return;
    };
    let leg = scenario.route.legs().first();
    let heading_rad = launch
        .heading_rad
        .unwrap_or_else(|| leg.map_or(0.0, Leg::start_course_rad));
    let angles = flying.q_wb.to_euler();
    let body = RigidBodyState::at_rest(
        scenario.start_m,
        Rotation::from_euler(EulerAngles {
            yaw_rad: heading_rad,
            pitch_rad: angles.pitch_rad + launch.climb_rad,
            roll_rad: angles.roll_rad,
        }),
    );
    let level = libm::cos(launch.climb_rad);
    let along = Vec3::new(
        level * libm::cos(heading_rad),
        level * libm::sin(heading_rad),
        -libm::sin(launch.climb_rad),
    );
    flight.set_launcher(Launcher::new(&launch, body, along));
    first.body = body.into();
    first.power = PowerState::default();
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

/// Puts the ground and the obstacles of `scenario` around `flight`, if it has any.
fn floor(
    flight: &mut WingFlight,
    scenario: &RouteScenario,
    airframe: &Airframe,
) -> Result<(), FlyError> {
    if scenario.ground.is_some() || !scenario.obstacles.is_empty() {
        let around = Surroundings {
            ground: scenario.ground.as_ref(),
            obstacles: &scenario.obstacles,
            breakable: false,
        };
        flight.set_contacts(Contacts::among(airframe, &around).map_err(FlyError::Ground)?);
    }
    Ok(())
}

/// Gives `flight` the wind of `scenario`, if it has one.
fn blow(flight: &mut WingFlight, scenario: &RouteScenario) -> Result<(), FlyError> {
    let Some(wind) = &scenario.wind else {
        return Ok(());
    };
    let span_m = flight.plant().aero().reference().span_m;
    let field = wind.field(span_m, scenario.seed).map_err(FlyError::Wind)?;
    flight.set_wind(field, -scenario.start_m.z);
    Ok(())
}

impl RouteSession {
    /// `scenario` with `airframe` at tick 0, in sea-level air and the scenario's wind.
    ///
    /// # Errors
    ///
    /// [`FlyError::Aircraft`] if the airframe is not a fixed-wing aircraft that can be built,
    /// [`FlyError::State`] if it cannot fly level at one of the route's airspeeds, and
    /// [`FlyError::Outblown`] if the wind at the start is not slower than it.
    pub fn new<'a>(
        scenario: &RouteScenario,
        craft: impl Into<Craft<'a>>,
    ) -> Result<Self, FlyError> {
        let Craft {
            airframe,
            design: known,
        } = craft.into();
        let choice = PropulsorChoice::default();
        let built = |own| {
            FixedWingPlant::from_airframe(own, choice, sea_level(), PHYSICS_HZ)
                .map_err(FlyError::Aircraft)
        };
        let (plant, known) = (built(airframe)?, built(known)?);
        check_airspeeds(&plant, &scenario.route)?;
        let mut first = start(&plant, scenario)?;
        let gains = design(&known, scenario.airspeed_m_s).map_err(FlyError::State)?;
        let energy = design_energy(&known, scenario.airspeed_m_s).map_err(FlyError::State)?;
        let autopilot = Autopilot::new(scenario.route.clone(), guidance(G0_M_S2), energy);
        let mode = WingMode::Route(Box::new(autopilot));
        let mut model = WingFlight::new(plant, gains, mode, PHYSICS_HZ)?;
        blow(&mut model, scenario)?;
        floor(&mut model, scenario, airframe)?;
        load(&mut model, scenario, &mut first);
        if let Some(sensing) = sensing(scenario.sensors, airframe, scenario.seed)? {
            model.set_sensing(sensing);
        }
        let mut session = Self {
            world: World::new(model, Rkmk4, first, PHYSICS_HZ)?,
            ticks: scenario.ticks,
            airspeed_m_s: scenario.airspeed_m_s,
            observer: Observer::new(
                scenario.ticks,
                &scenario.assertions,
                scenario.ground.is_some() || !scenario.obstacles.is_empty(),
                false,
            )?,
            inputs: InputLog::with_capacity(0),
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

    /// Has the motor and the control surfaces do what an autopilot outside the engine says, from this tick
    /// on until the next outputs, instead of the airframe's controller; of several at a tick, the last
    /// count. The route is then what the flight is measured against. After its end it does nothing.
    ///
    /// # Errors
    ///
    /// [`FlyError::Output`] if one of them is out of range.
    pub fn drive(&mut self, outputs: &Actuators) -> Result<(), FlyError> {
        let now = (self.tick(), self.ticks);
        record_outputs(&mut self.inputs, now, outputs)
    }

    /// Gives the flight `input`, as [`RouteSession::drive`].
    ///
    /// # Errors
    ///
    /// As that, and [`FlyError::Unpiloted`] for a pilot's command.
    pub fn give(&mut self, input: Input) -> Result<(), FlyError> {
        match input {
            Input::Pilot(_) => Err(FlyError::Unpiloted),
            Input::Autopilot(outputs) => self.drive(&outputs),
        }
    }

    /// What an autopilot has given the flight so far, each with the tick it took effect at.
    #[must_use]
    pub const fn inputs(&self) -> &InputLog<Input> {
        &self.inputs
    }

    /// One tick, with the outputs that are due, and what is recorded after it.
    fn tick_once(&mut self) -> Result<(), FlyError> {
        let tick = self.tick();
        let due = self.inputs.events().last();
        if let Some(Input::Autopilot(outputs)) = due
            .filter(|event| event.tick == tick)
            .map(|event| event.input)
        {
            self.world.model_mut().drive(&outputs);
        }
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

    /// Where the propeller carries its thrust and the main wing its lift now, computed when asked
    /// for.
    #[must_use]
    pub fn loading(&self, carriers: &Carriers) -> Loading {
        wing_loading(self.world.model().plant(), self.world.current(), carriers)
    }

    /// What the sensors read now, if they run.
    #[must_use]
    pub fn readings(&self) -> Option<&Readings> {
        self.flight().sensing().map(Sensing::readings)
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
        let contacts = self.world.model().contacts();
        self.observer
            .flown(self.tick(), self.state_hash(), contacts)
    }

    fn observe(&mut self) -> Result<(), FlyError> {
        self.world.checkpoint(self.observer.checkpoints_mut())?;
        let clock = self.world.clock();
        let (flight, state) = (self.world.model(), self.world.current());
        self.observer
            .note_contact(clock.time_s(), flight.contacts())?;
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
        Check::Tracking { .. }
        | Check::Tilt { .. }
        | Check::Swing { .. }
        | Check::Position { .. } => return None,
    };
    value.is_finite().then_some(value.abs())
}

/// Flies `scenario` with `airframe` from start to end. A state that is not finite does not stop the
/// run: it fails the assertions instead.
///
/// # Errors
///
/// As [`RouteSession::new`].
pub fn fly_route<'a>(
    scenario: &RouteScenario,
    craft: impl Into<Craft<'a>>,
) -> Result<Flown, FlyError> {
    let inputs = InputLog::with_capacity(0);
    fly_route_recorded(scenario, craft, &inputs, scenario.ticks)
}

/// Flies `scenario` as [`fly_route`] does, for `ticks` or to its end, giving it each of `inputs` at its tick.
///
/// # Errors
///
/// As [`fly_route`], and as [`RouteSession::give`] for an input that cannot be flown.
pub fn fly_route_recorded<'a>(
    scenario: &RouteScenario,
    craft: impl Into<Craft<'a>>,
    inputs: &InputLog<Input>,
    ticks: u64,
) -> Result<Flown, FlyError> {
    let mut session = RouteSession::new(scenario, craft)?;
    let mut replay = Replay::new(inputs);
    for _ in 0..ticks.min(scenario.ticks) {
        for event in replay.due(session.tick()) {
            session.give(event.input)?;
        }
        session.tick_once()?;
    }
    Ok(session.flown())
}
