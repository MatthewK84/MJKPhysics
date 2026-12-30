//! What breaks when an aircraft crashes
//! ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)): propellers that strike something, and
//! a battery that its strap cannot hold, Eqs. (CRA-3) to (CRA-7).
//!
//! A part that comes off is a body of its own from then on: it falls, and touches what stands around.
//! It passes through the aircraft it came from.

use mjk_aero::rotor::Spin;
use mjk_contact::{BodyId, ContactWorld, Fixture, Material, SceneError};
use mjk_dynamics::RigidBodyState;
use mjk_dynamics::mass::MassProperties;
use mjk_math::{Body, Rotation, StateHash, StateHasher, Vec3, World};

use super::crash::{CrashKind, CrashLog, Push};
use super::falling::place_falling;
use crate::config::{Airframe, LooseBattery, LoosePropellers, disks};
use crate::vehicle::MAX_ROTORS;

/// How long a strap remembers a jolt, s, Eq. (CRA-5).
pub const STRAP_S: f64 = 0.02;

/// The least radius at which a blade is hit, as a share of its tip's.
const INNERMOST: f64 = 0.5;

/// A part that can come off.
#[derive(Clone, Debug, PartialEq)]
struct Loose {
    body: BodyId,
    /// Its center of mass is from the airframe's reference point.
    props: MassProperties,
    /// Where it is, once it is off.
    state: Option<RigidBodyState>,
}

/// A rotor's propeller.
#[derive(Clone, Debug, PartialEq)]
struct Blades {
    loose: Loose,
    /// The direction about which it turns, by the right hand.
    turn_b: Vec3<Body>,
    radius_m: f64,
    /// What turns with it, kg·m².
    inertia_kg_m2: f64,
    /// The share of the energy that breaks it that it has taken, Eq. (CRA-4).
    damage: f64,
    /// True if it comes off without a strike.
    is_loose: bool,
    /// The impulse of its strikes, N·s.
    struck_n_s: Vec3<World>,
}

/// The battery on its strap.
#[derive(Clone, Debug, PartialEq)]
struct Strapped {
    loose: Loose,
    holds_n_s: f64,
    /// What the strap has lately given it, N·s, Eq. (CRA-5).
    jolt_n_s: Vec3<World>,
}

/// A part that is off the aircraft.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoosePart {
    /// The number of its rotor; none for the battery.
    pub rotor: Option<usize>,
    /// Where it is, and how it moves.
    pub state: RigidBodyState,
}

/// What of an aircraft can break, and what has.
#[derive(Clone, Debug, PartialEq)]
pub struct Breakage {
    aircraft: BodyId,
    /// The mass properties of what is left.
    props: MassProperties,
    /// The center of mass of the whole.
    whole_m: Vec3<Body>,
    /// The number of the first propeller's disk among the aircraft's shapes and parts.
    first: usize,
    blades: Vec<Blades>,
    breaks_j: f64,
    battery: Option<Strapped>,
}

/// Where a part of the aircraft touches something.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    /// What the two do to each other.
    pub push: Push,
    /// Where, m.
    pub at_m: Vec3<World>,
    /// The speed at which they meet, m/s.
    pub approach_m_s: f64,
}

/// What blades that strike something do to the aircraft.
struct Blow {
    impulse_n_s: Vec3<World>,
    energy_j: f64,
}

/// The disks that the propellers of `airframe` sweep, from its center of mass, if they touch anything.
/// They are of `material`, and springy.
#[must_use]
pub fn swept(airframe: &Airframe, material: Material) -> Vec<(Fixture, Material)> {
    let own = airframe.crash.as_ref().and_then(|crash| crash.propellers);
    let cg_m = airframe.mass.cg_m();
    let made = own.into_iter().flat_map(|own| {
        let springy = Material {
            spring: Some(own.spring),
            ..material
        };
        disks(airframe).filter_map(move |((hub_m, axis_b), radius_m)| {
            let disk = own.disk((hub_m - cg_m, axis_b), radius_m).ok()?;
            Some((disk, springy))
        })
    });
    made.collect()
}

impl Loose {
    /// A part in `world`, which nothing touches until it comes off `aircraft`.
    fn new(
        world: &mut ContactWorld,
        aircraft: BodyId,
        props: MassProperties,
        (fixture, material): (Fixture, Material),
    ) -> Result<Self, SceneError> {
        let body = world.add_body(&props, &[(fixture, material)])?;
        world.set_solid(body, 0, false);
        world.let_through(aircraft, body);
        Ok(Self {
            body,
            props,
            state: None,
        })
    }

    /// Lets it go from an aircraft in `state`, whose mass properties become those of what is left,
    /// Eq. (CRA-6). False if it is off already.
    fn release(
        &mut self,
        world: &mut ContactWorld,
        (aircraft, whole): &mut (BodyId, MassProperties),
        state: &mut RigidBodyState,
    ) -> bool {
        // What is left was checked when the airframe was loaded.
        let left = whole.without(&self.props).ok();
        let Some(left) = left.filter(|_| self.state.is_none()) else {
            return false;
        };
        self.state = Some(shifted(state, self.props.cg_m() - whole.cg_m()));
        world.set_solid(self.body, 0, true);
        let by_m = left.cg_m() - whole.cg_m();
        world.reweigh(*aircraft, &left, by_m);
        *state = shifted(state, by_m);
        *whole = left;
        true
    }
}

/// The state of the point at `by_m` from the center of mass of a body in `state`.
fn shifted(state: &RigidBodyState, by_m: Vec3<Body>) -> RigidBodyState {
    let arm_m = state.q_wb.rotate(by_m);
    let omega = state.q_wb.rotate(state.omega_rad_s);
    RigidBodyState {
        position_m: state.position_m + arm_m,
        velocity_m_s: state.velocity_m_s + omega.cross(arm_m),
        ..*state
    }
}

impl Blades {
    /// The share of its loads it still gives, Eq. (CRA-4).
    fn left(&self) -> f64 {
        (1.0 - self.damage).max(0.0)
    }

    /// Whether nothing holds them any more.
    fn is_free(&self) -> bool {
        self.is_loose || self.damage >= 1.0
    }

    /// Adds `impulse_n_s` to what they have been given.
    fn feel(&mut self, impulse_n_s: Vec3<World>) {
        self.struck_n_s += impulse_n_s;
    }

    /// The blow of the blades, which turn at `speed_rad_s`, where they touch at `at_m`: they stop,
    /// Eq. (CRA-3).
    fn blow(
        &self,
        (hub_m, axis): (Vec3<World>, Vec3<World>),
        at_m: Vec3<World>,
        speed_rad_s: f64,
    ) -> Blow {
        let out = at_m - hub_m;
        let across = out - axis * out.dot(axis);
        let radius_m = across.norm().max(INNERMOST * self.radius_m);
        let along = axis.cross(across).normalized().unwrap_or_else(Vec3::zero);
        let spin = self.inertia_kg_m2 * speed_rad_s;
        Blow {
            impulse_n_s: -(along * (spin / radius_m)),
            energy_j: 0.5 * spin * speed_rad_s,
        }
    }
}

impl Breakage {
    /// What breaks off `airframe`, the body `aircraft` of `world`, whose rotors turn `inertias_kg_m2`; its
    /// propellers' disks are its shapes from number `first` on.
    ///
    /// # Errors
    ///
    /// [`SceneError`] if the world has no room for the parts.
    pub fn new(
        world: &mut ContactWorld,
        (aircraft, airframe): (BodyId, &Airframe),
        first: usize,
        (inertias_kg_m2, material): (&[f64], Material),
    ) -> Result<Self, SceneError> {
        let crash = airframe.crash.as_ref();
        let propellers = crash.and_then(|own| own.propellers);
        let turning = inertias_kg_m2.iter().enumerate();
        let blades = turning.filter_map(|(number, inertia_kg_m2)| {
            let own = (airframe, propellers.as_ref()?);
            let one = propeller((world, aircraft), own, (number, *inertia_kg_m2), material);
            one.transpose()
        });
        let blades = blades.collect::<Result<Vec<Blades>, SceneError>>()?;
        let battery = crash.and_then(|own| own.battery.as_ref());
        let battery = battery.map(|own| strapped(world, aircraft, own, material));
        Ok(Self {
            aircraft,
            props: airframe.mass,
            whole_m: airframe.mass.cg_m(),
            first,
            blades,
            breaks_j: propellers.map_or(f64::INFINITY, |own| own.breaks_j),
            battery: battery.transpose()?,
        })
    }

    /// The mass properties of what is left of the aircraft.
    #[must_use]
    pub const fn props(&self) -> &MassProperties {
        &self.props
    }

    /// The share of its loads that each rotor still gives, Eq. (CRA-4).
    #[must_use]
    pub fn left(&self) -> [f64; MAX_ROTORS] {
        let mut shares = [1.0; MAX_ROTORS];
        for (share, blades) in shares.iter_mut().zip(&self.blades) {
            *share = blades.left();
        }
        shares
    }

    /// How far the center of mass has moved in the aircraft since parts came off, m.
    #[must_use]
    pub fn shift_m(&self) -> Vec3<Body> {
        self.props.cg_m() - self.whole_m
    }

    /// True once the battery is off.
    #[must_use]
    pub fn has_lost_battery(&self) -> bool {
        let own = self.battery.as_ref();
        own.is_some_and(|battery| battery.loose.state.is_some())
    }

    /// The parts that are off.
    pub fn loose(&self) -> impl Iterator<Item = LoosePart> {
        let propellers = self.blades.iter().enumerate();
        let propellers = propellers.map(|(rotor, own)| (Some(rotor), &own.loose));
        let battery = self.battery.iter().map(|own| (None, &own.loose));
        let all = propellers.chain(battery);
        all.filter_map(|(rotor, own)| {
            Some(LoosePart {
                rotor,
                state: own.state?,
            })
        })
    }

    fn parts_mut(&mut self) -> impl Iterator<Item = &mut Loose> {
        let battery = self.battery.iter_mut().map(|own| &mut own.loose);
        self.blades
            .iter_mut()
            .map(|own| &mut own.loose)
            .chain(battery)
    }

    /// Hands `world` the steps of `dt_s` that the parts that are off would take.
    pub fn place(&mut self, world: &mut ContactWorld, dt_s: f64) {
        for own in self.parts_mut() {
            if let Some(state) = &own.state {
                place_falling(world, own.body, (&own.props, state), dt_s);
            }
        }
    }

    /// Takes the ends of their steps that `world` found.
    pub fn follow(&mut self, world: &ContactWorld) {
        for own in self.parts_mut() {
            if own.state.is_some() {
                own.state = world.state(own.body);
            }
        }
    }

    /// Stops each rotor whose blades touch something at `hits`, and gives the aircraft in `state` their
    /// blows, Eqs. (CRA-3) and (CRA-4).
    pub fn strike(
        &mut self,
        (time_s, log): (f64, &mut CrashLog),
        hits: impl Iterator<Item = Hit>,
        state: &mut RigidBodyState,
        speeds_rad_s: &mut [f64],
    ) {
        for hit in hits {
            let rotor = hit.push.part.checked_sub(self.first);
            let blades = rotor.and_then(|number| self.blades.get_mut(number));
            let speed = rotor.and_then(|number| speeds_rad_s.get_mut(number));
            let Some((own, speed)) = blades.zip(speed) else {
                continue;
            };
            let arm_m = state
                .q_wb
                .rotate(own.loose.props.cg_m() - self.props.cg_m());
            let turning = (state.position_m + arm_m, state.q_wb.rotate(own.turn_b));
            let blow = own.blow(turning, hit.at_m, *speed);
            let tip_m_s = *speed * own.radius_m;
            *speed = 0.0;
            own.damage += blow.energy_j / self.breaks_j;
            own.feel(blow.impulse_n_s);
            state.velocity_m_s += blow.impulse_n_s / self.props.mass_kg();
            let moment_b = state.q_wb.inverse().rotate(arm_m.cross(blow.impulse_n_s));
            state.omega_rad_s += self.props.inertia_inverse() * moment_b;
            let push = Push {
                impulse_n_s: blow.impulse_n_s,
                energy_j: blow.energy_j,
                ..hit.push
            };
            log.note(time_s, &push, CrashKind::Strike, tip_m_s);
        }
    }

    /// Lets the strap of the battery feel a step of `dt_s` in which contacts moved the aircraft from
    /// `free` to `state`, Eq. (CRA-5).
    pub fn jolt(&mut self, free: &RigidBodyState, state: &RigidBodyState, dt_s: f64) {
        let cg_m = self.props.cg_m();
        if let Some(own) = &mut self.battery {
            let arm_m = own.loose.props.cg_m() - cg_m;
            let velocity = |end: &RigidBodyState| shifted(end, arm_m).velocity_m_s;
            let given = (velocity(state) - velocity(free)) * own.loose.props.mass_kg();
            own.jolt_n_s = own.jolt_n_s * libm::exp(-dt_s / STRAP_S) + given;
        }
    }

    /// Lets the propeller of `rotor` come off when the next step ends, with nothing striking it.
    pub fn loosen(&mut self, rotor: usize) {
        if let Some(own) = self.blades.get_mut(rotor) {
            own.is_loose = true;
        }
    }

    /// Lets go of what has broken off the aircraft in `state`.
    pub fn shed(
        &mut self,
        (time_s, log): (f64, &mut CrashLog),
        world: &mut ContactWorld,
        state: &mut RigidBodyState,
    ) {
        let mut rest = (self.aircraft, self.props);
        for (rotor, own) in self.blades.iter_mut().enumerate() {
            if own.is_free() && own.loose.release(world, &mut rest, state) {
                world.set_solid(self.aircraft, self.first + rotor, false);
                let taken = (own.struck_n_s, own.damage * self.breaks_j);
                log.lose(time_s, self.first + rotor, taken);
            }
        }
        if let Some(own) = &mut self.battery {
            let jolt_n_s = own.jolt_n_s.norm();
            let is_free = jolt_n_s.total_cmp(&own.holds_n_s).is_gt();
            if is_free && own.loose.release(world, &mut rest, state) {
                let energy_j = 0.5 * jolt_n_s * jolt_n_s / own.loose.props.mass_kg();
                log.lose(
                    time_s,
                    self.first + self.blades.len(),
                    (own.jolt_n_s, energy_j),
                );
            }
        }
        (_, self.props) = rest;
    }
}

/// The propeller of rotor `number`, which turns `inertia_kg_m2`, if it has a size.
fn propeller(
    (world, aircraft): (&mut ContactWorld, BodyId),
    (airframe, own): (&Airframe, &LoosePropellers),
    (number, inertia_kg_m2): (usize, f64),
    material: Material,
) -> Result<Option<Blades>, SceneError> {
    let Some(((hub_m, axis_b), radius_m)) = disks(airframe).nth(number) else {
        return Ok(None);
    };
    let made = own.props((hub_m, axis_b), radius_m);
    let disk = own.disk((Vec3::zero(), axis_b), radius_m).ok();
    let (Some((props, disk)), Some(rotor)) = (made.zip(disk), airframe.rotors.get(number)) else {
        return Ok(None);
    };
    Ok(Some(Blades {
        loose: Loose::new(world, aircraft, props, (disk, material))?,
        turn_b: match rotor.spin.sense() {
            Spin::CounterClockwise => axis_b,
            Spin::Clockwise => -axis_b,
        },
        radius_m,
        inertia_kg_m2,
        damage: 0.0,
        is_loose: false,
        struck_n_s: Vec3::zero(),
    }))
}

fn strapped(
    world: &mut ContactWorld,
    aircraft: BodyId,
    own: &LooseBattery,
    material: Material,
) -> Result<Strapped, SceneError> {
    let fixture = Fixture {
        shape: own.shape.clone(),
        position_m: Vec3::zero(),
        q_bp: Rotation::identity(),
    };
    Ok(Strapped {
        loose: Loose::new(world, aircraft, own.props, (fixture, material))?,
        holds_n_s: own.holds_n_s,
        jolt_n_s: Vec3::zero(),
    })
}

impl StateHash for Breakage {
    /// What each part has taken, and where those are that are off.
    fn hash_state(&self, hasher: &mut StateHasher) {
        for own in &self.blades {
            own.damage.hash_state(hasher);
            own.struck_n_s.hash_state(hasher);
        }
        if let Some(own) = &self.battery {
            own.jolt_n_s.hash_state(hasher);
        }
        for own in self.loose() {
            own.state.hash_state(hasher);
        }
    }
}
