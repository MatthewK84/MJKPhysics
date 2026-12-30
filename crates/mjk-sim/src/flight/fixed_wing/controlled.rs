//! The aircraft under its flight controller
//! ([#49](https://github.com/MatthewK84/MJKPhysics/issues/49)).
//!
//! On each tick, before the step, reading the true state at its start, the inner loops run if
//! due, at [`WING_HZ`], and hold their controls until they next run. The surfaces take what they
//! can give of them, and a control that was cut keeps its loop's integral still. In wind
//! ([#54](https://github.com/MatthewK84/MJKPhysics/issues/54)) the air at the aircraft is found
//! first and held for the step.

use mjk_aero::actuator::MAX_SURFACES;
use mjk_aero::fixed_wing::Deflections;
use mjk_aero::propulsion::{CutoffEvent, EscState};
use mjk_control::fixed_wing::{
    AttitudeDemand, Autopilot, InnerLoops, Motion, WingControls, WingFeedback, WingGains,
    WingPilot, WingPilotCommand, WingState,
};
use mjk_control::multirotor::PilotError;
use mjk_dynamics::{Clock, Model, Rate, RateError};
use mjk_env::wind::{WindField, WindSample};
use mjk_math::{StateHash, StateHasher};

use super::{FixedWingPlant, FixedWingState, HeldInputs};
use crate::autopilot::Actuators;
use crate::flight::contacts::Contacts;
use crate::flight::launch::Launcher;
use crate::flight::sensing::{Instant, Sensing};

/// The inner loops' rate, Hz.
pub const WING_HZ: u32 = 500;

/// The autopilot's rate, Hz.
pub const AUTOPILOT_HZ: u32 = 50;

/// The least difference that counts as a control cut, rad.
const CUT_RAD: f64 = 1e-9;

/// What a controlled aircraft flies.
#[derive(Clone, Debug, PartialEq)]
pub enum WingMode {
    /// An attitude and throttle.
    Attitude(AttitudeDemand),
    /// A pilot's sticks.
    Pilot(WingPilot),
    /// A route.
    Route(Box<Autopilot>),
}

/// A fixed-wing aircraft under its flight controller.
#[derive(Clone, Debug, PartialEq)]
pub struct WingFlight {
    plant: FixedWingPlant,
    wind: Option<WindField>,
    contacts: Option<Contacts>,
    launcher: Option<Launcher>,
    sensing: Option<Box<Sensing>>,
    esc: EscState,
    loops: InnerLoops,
    mode: WingMode,
    due: Rate,
    outer_due: Rate,
    /// What the autopilot, or else the mode, last asked for.
    asked: AttitudeDemand,
    controls: WingControls,
    held_rad: [f64; MAX_SURFACES],
    feedback: WingFeedback,
    cutoff: Option<CutoffEvent>,
    /// The outputs of an autopilot outside the engine, once it flies instead of the loops.
    driven: Option<Actuators>,
}

/// What the controller reads of the aircraft in state `y`; none if the state is not usable.
#[must_use]
pub fn wing_state(plant: &FixedWingPlant, y: &FixedWingState) -> Option<WingState> {
    let state = y.body.to_state()?;
    let air = plant.loads_in(&state, y)?.aero.air;
    let angles = state.q_wb.to_euler();
    Some(WingState {
        roll_rad: angles.roll_rad,
        pitch_rad: angles.pitch_rad,
        omega_b: state.omega_rad_s,
        airspeed_m_s: air.airspeed_m_s,
        alpha_rad: air.alpha_rad,
        beta_rad: air.beta_rad,
    })
}

/// Where the aircraft in state `y` is and moves.
#[must_use]
pub const fn motion(y: &FixedWingState) -> Motion {
    Motion {
        position_m: y.body.position,
        velocity_m_s: y.body.velocity,
    }
}

impl WingFlight {
    /// `plant`, trimmed as the gains say, flown in `mode` at `physics_hz`.
    ///
    /// # Errors
    ///
    /// A [`RateError`] if [`WING_HZ`] does not divide `physics_hz`.
    pub fn new(
        mut plant: FixedWingPlant,
        gains: WingGains,
        mode: WingMode,
        physics_hz: u32,
    ) -> Result<Self, RateError> {
        let due = Rate::new(physics_hz, WING_HZ)?;
        let controls = gains.trim;
        let esc = plant.propulsor.esc().start(controls.throttle);
        let held_rad = plant.mixer.surfaces(&deflections(&controls));
        plant.hold(&HeldInputs {
            duty: esc.duty(),
            surfaces_rad: held_rad,
        });
        Ok(Self {
            plant,
            wind: None,
            contacts: None,
            launcher: None,
            sensing: None,
            esc,
            loops: InnerLoops::new(gains),
            mode,
            due,
            outer_due: Rate::new(physics_hz, AUTOPILOT_HZ)?,
            asked: AttitudeDemand::default(),
            controls,
            held_rad,
            feedback: WingFeedback::default(),
            cutoff: None,
            driven: None,
        })
    }

    /// The wind it flies in, if there is any.
    #[must_use]
    pub const fn wind(&self) -> Option<&WindField> {
        self.wind.as_ref()
    }

    /// Flies in `wind` from the next tick on, starting `height_m` above the ground.
    pub fn set_wind(&mut self, wind: WindField, height_m: f64) {
        self.plant
            .set_wind(WindSample::steady(*wind.steady(), height_m));
        self.wind = Some(wind);
    }

    /// Starts in `launcher`, with the surfaces trimmed and the motor stopped until it lets go.
    pub fn set_launcher(&mut self, launcher: Launcher) {
        self.launcher = Some(launcher);
        self.esc = self.plant.propulsor.esc().start(0.0);
        self.plant.hold(&HeldInputs {
            duty: self.esc.duty(),
            surfaces_rad: self.held_rad,
        });
    }

    /// The launcher, if the aircraft starts in one.
    #[must_use]
    pub const fn launcher(&self) -> Option<&Launcher> {
        self.launcher.as_ref()
    }

    /// True while a launcher still pushes the aircraft.
    fn is_launching(&self) -> bool {
        self.launcher
            .is_some_and(|launcher| launcher.released_s().is_none())
    }

    /// The throttle that the motor gets at `time_s`: none until the launcher frees it, unless an autopilot
    /// outside the engine decides on it.
    fn throttle(&self, time_s: f64) -> f64 {
        if self.driven.is_some() {
            return self.controls.throttle;
        }
        let is_free = self
            .launcher
            .is_none_or(|launcher| launcher.frees_motor(time_s));
        if is_free { self.controls.throttle } else { 0.0 }
    }

    /// Reads the aircraft with `sensing` from the next tick on.
    pub fn set_sensing(&mut self, sensing: Sensing) {
        self.sensing = Some(Box::new(sensing));
    }

    /// The sensors, if they run.
    #[must_use]
    pub fn sensing(&self) -> Option<&Sensing> {
        self.sensing.as_deref()
    }

    /// Gives what can touch the aircraft.
    pub fn set_contacts(&mut self, contacts: Contacts) {
        self.contacts = Some(contacts);
    }

    /// What it touches, if it can touch anything.
    #[must_use]
    pub const fn contacts(&self) -> Option<&Contacts> {
        self.contacts.as_ref()
    }

    /// The aircraft.
    #[must_use]
    pub const fn plant(&self) -> &FixedWingPlant {
        &self.plant
    }

    /// The controller.
    #[must_use]
    pub const fn loops(&self) -> &InnerLoops {
        &self.loops
    }

    /// What it flies.
    #[must_use]
    pub const fn mode(&self) -> &WingMode {
        &self.mode
    }

    /// The autopilot, if a route is flown.
    #[must_use]
    pub const fn autopilot(&self) -> Option<&Autopilot> {
        match &self.mode {
            WingMode::Route(autopilot) => Some(autopilot),
            WingMode::Attitude(_) | WingMode::Pilot(_) => None,
        }
    }

    /// The autopilot, if a route is flown, to give it another.
    pub const fn autopilot_mut(&mut self) -> Option<&mut Autopilot> {
        match &mut self.mode {
            WingMode::Route(autopilot) => Some(autopilot),
            WingMode::Attitude(_) | WingMode::Pilot(_) => None,
        }
    }

    /// Flies `mode` from the loops' next tick on.
    pub fn set_mode(&mut self, mode: WingMode) {
        self.mode = mode;
    }

    /// Flies the pilot's `command` from the loops' next tick on.
    ///
    /// # Errors
    ///
    /// A [`PilotError`] for a stick out of range; what was flown before goes on.
    pub fn pilot(&mut self, command: WingPilotCommand) -> Result<(), PilotError> {
        command.check()?;
        match &mut self.mode {
            WingMode::Pilot(pilot) => pilot.ask(command),
            WingMode::Attitude(_) | WingMode::Route(_) => {
                self.mode = WingMode::Pilot(WingPilot::new(command));
            }
        }
        Ok(())
    }

    /// Has the first motor and the control surfaces do what `outputs` says, from the next tick on until the
    /// next outputs, instead of what the loops ask for. It is the caller's to [check](Actuators::check).
    pub const fn drive(&mut self, outputs: &Actuators) {
        self.driven = Some(*outputs);
    }

    /// True while an autopilot outside the engine flies and the loops rest.
    #[must_use]
    pub const fn is_driven(&self) -> bool {
        self.driven.is_some()
    }

    /// The attitude and throttle the loops were last given.
    #[must_use]
    pub const fn asked(&self) -> &AttitudeDemand {
        &self.asked
    }

    /// The controls the loops last asked for.
    #[must_use]
    pub const fn controls(&self) -> &WingControls {
        &self.controls
    }

    /// Which of them the surfaces could not give in full.
    #[must_use]
    pub const fn feedback(&self) -> WingFeedback {
        self.feedback
    }

    /// The battery's cutoff, once it has happened.
    #[must_use]
    pub const fn cutoff(&self) -> Option<CutoffEvent> {
        self.cutoff
    }

    /// The autopilot's tick, if a route is flown, for the aircraft in state `now` and `motion`.
    fn guide(&mut self, now: &WingState, motion: &Motion) {
        if let WingMode::Route(autopilot) = &mut self.mode {
            let dt_s = 1.0 / f64::from(AUTOPILOT_HZ);
            self.asked = autopilot.demand(now, motion, dt_s);
        }
    }

    /// Does what `outputs` says, and keeps up with where along its route the aircraft in state `y` is.
    fn obey(&mut self, outputs: &Actuators, y: &FixedWingState) {
        let [throttle, ..] = outputs.motors;
        self.controls.throttle = throttle;
        let limits = self.plant.surface_limits_rad();
        let asked = outputs.surfaces.iter().zip(limits);
        for (angle, (part, (low, high))) in self.held_rad.iter_mut().zip(asked) {
            let most = if part.is_sign_negative() { -low } else { high };
            *angle = part * most;
        }
        if let WingMode::Route(autopilot) = &mut self.mode {
            autopilot.watch(&motion(y));
        }
    }

    /// The loops' tick for the aircraft in state `now`.
    fn control(&mut self, now: &WingState) {
        let dt_s = 1.0 / f64::from(WING_HZ);
        self.asked = match &mut self.mode {
            WingMode::Attitude(demand) => *demand,
            WingMode::Pilot(pilot) => pilot.demand(now, self.loops.gains(), dt_s),
            WingMode::Route(_) => self.asked,
        };
        self.controls = self.loops.update(&self.asked, now, self.feedback, dt_s);
        let asked = deflections(&self.controls);
        self.held_rad = self.plant.mixer.surfaces(&asked);
        for (angle, (low, high)) in self
            .held_rad
            .iter_mut()
            .zip(self.plant.surface_limits_rad())
        {
            *angle = angle.clamp(low, high);
        }
        let given = self.plant.mixer.controls(&self.held_rad);
        let cut = |wanted: f64, found: f64| (CUT_RAD..).contains(&(wanted - found).abs());
        self.feedback = WingFeedback {
            elevator_cut: cut(asked.elevator_rad, given.elevator_rad),
            aileron_cut: cut(asked.aileron_rad, given.aileron_rad),
            rudder_cut: cut(asked.rudder_rad, given.rudder_rad),
        };
    }
}

/// The deflections among `controls`.
const fn deflections(controls: &WingControls) -> Deflections {
    Deflections {
        elevator_rad: controls.elevator_rad,
        aileron_rad: controls.aileron_rad,
        rudder_rad: controls.rudder_rad,
    }
}

impl Model for WingFlight {
    type System = FixedWingPlant;

    fn system(&self) -> &FixedWingPlant {
        &self.plant
    }

    fn update(&mut self, clock: &Clock, y: &FixedWingState) {
        if let Some(contacts) = &mut self.contacts {
            contacts.begin(&y.body);
        }
        if let Some(sensing) = &mut self.sensing {
            sensing.begin(&y.body);
        }
        if let Some(wind) = &mut self.wind {
            let height_m = -y.body.position.z;
            let sample = wind.step(clock.time_s(), height_m, y.body.velocity);
            self.plant.set_wind(sample);
        }
        let push = self
            .launcher
            .and_then(|launcher| launcher.push(clock.time_s(), clock.dt_s()));
        self.plant.set_launch(push);
        if let Some(outputs) = self.driven {
            self.obey(&outputs, y);
        } else if !self.is_launching()
            && self.due.is_due(clock.tick())
            && let Some(now) = wing_state(&self.plant, y)
        {
            if self.outer_due.is_due(clock.tick()) {
                self.guide(&now, &motion(y));
            }
            self.control(&now);
        }
        let throttle = self.throttle(clock.time_s());
        let inputs = HeldInputs {
            duty: self.esc.update(throttle),
            surfaces_rad: self.held_rad,
        };
        self.plant.hold(&inputs);
    }

    fn after_step(&mut self, clock: &Clock, y: &mut FixedWingState) {
        if self.is_launching() {
            if let Some(launcher) = &mut self.launcher {
                launcher.guide(clock.time_s(), &mut y.body);
            }
        } else if let Some(contacts) = &mut self.contacts {
            contacts.finish(&mut y.body, clock.dt_s());
            contacts.crash((clock.time_s(), clock.dt_s()), &mut y.body, &mut []);
        }
        *y = self.plant.settle(y);
        if let Some(event) = self.plant.check_cutoff(clock.time_s(), y) {
            self.cutoff = Some(event);
        }
        if let Some(sensing) = &mut self.sensing {
            let speed = self.plant.propeller_speed_rad_s(y);
            sensing.finish(&Instant {
                clock,
                body: &y.body,
                gravity_w: self.plant.gravity_m_s2(),
                air: self.plant.air(),
                through_air_w: self.plant.through_air_w(y.body.velocity),
                speeds_rad_s: &[speed],
                current_a: self.plant.bus(y).map_or(f64::NAN, |bus| bus.current_a),
                contacts: self.contacts.as_ref(),
            });
        }
    }
}

impl StateHash for WingFlight {
    /// The plant's held inputs and cutoff latch, the throttle, and the wind, the ground,
    /// the launcher and the sensors if there are any.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.plant.hash_state(hasher);
        self.controls.throttle.hash_state(hasher);
        if let Some(wind) = &self.wind {
            wind.hash_state(hasher);
        }
        if let Some(contacts) = &self.contacts {
            contacts.hash_state(hasher);
        }
        if let Some(launcher) = &self.launcher {
            launcher.hash_state(hasher);
        }
        if let Some(sensing) = &self.sensing {
            sensing.hash_state(hasher);
        }
    }
}
