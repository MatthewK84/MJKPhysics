//! Crashes, one step at a time ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)): aircraft that
//! coast into something, without weight or air, so that whatever changes their motion is a blow. The
//! log tells its impulse and energy, propellers stop where they strike, and what comes off takes its
//! share of the momentum with it.

use mjk_aero::propulsion::{MotorSpeed, PowerState};
use mjk_aero::rotor::RotorTier;
use mjk_contact::{ContactWorld, Material};
use mjk_dynamics::mass::MassProperties;
use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState};
use mjk_math::{Body, Rotation, Vec3, World, state_hash};
use mjk_sim::config::{Airframe, Scenario, load_airframe, load_scenario, sea_level};
use mjk_sim::flight::breakage::{Breakage, Hit, STRAP_S};
use mjk_sim::flight::contacts::{Contacts, Surroundings};
use mjk_sim::flight::crash::{
    BLOW_S, Crash, CrashKind, CrashLog, LEAST_BLOW_M_S, MAX_CRASHES, Push,
};
use mjk_sim::flight::plant::{PlantState, VehiclePlant};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const DT_S: f64 = 1e-3;

type Failure = Box<dyn std::error::Error>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("airframe.toml", text)?.airframe)
}

/// The X500 whose propellers take `breaks_j` and whose battery's strap holds `holds_n_s`.
fn x500(breaks_j: f64, holds_n_s: f64) -> Result<Airframe, Failure> {
    let mut own = airframe(X500)?;
    let crash = own.crash.as_mut().ok_or("a [crash] table")?;
    crash.propellers.as_mut().ok_or("propellers")?.breaks_j = breaks_j;
    crash.battery.as_mut().ok_or("a battery")?.holds_n_s = holds_n_s;
    Ok(own)
}

/// How far a crooked aircraft's center of mass is from where it should be, m.
const OFF_M: Vec3<Body> = Vec3::new(0.05, -0.03, 0.01);

/// `own` with its center of mass off by [`OFF_M`].
fn crooked(mut own: Airframe) -> Result<Airframe, Failure> {
    let cg_m = own.mass.cg_m() + OFF_M;
    let moved = MassProperties::new(own.mass.mass_kg(), cg_m, own.mass.inertia_kg_m2());
    own.mass = moved.map_err(|problem| format!("{problem:?}"))?;
    Ok(own)
}

/// What stands around, as `rest` of a scenario says.
fn around(rest: &str) -> Result<Scenario, Failure> {
    let text = format!(
        "schema_version = 1\nkind = \"scenario\"\nname = \"around\"\nairframe = \"quad.toml\"\n\
         duration_s = 1.0\nstart_m = [0.0, 0.0, -3.0]\ncruise_m_s = 1.0\nmission = []\n{rest}"
    );
    Ok(load_scenario("around.toml", &text)?)
}

/// An aircraft that coasts, and its rotors, which keep their speeds.
struct Rig {
    contacts: Contacts,
    state: RigidBodyState,
    speeds: [f64; 4],
    ticks: u32,
}

impl Rig {
    fn new(
        airframe: &Airframe,
        scenario: &Scenario,
        state: RigidBodyState,
    ) -> Result<Self, Failure> {
        let places = Surroundings {
            ground: scenario.ground.as_ref(),
            obstacles: &scenario.obstacles,
            breakable: scenario.breakable,
        };
        Ok(Self {
            contacts: Contacts::among(airframe, &places)?,
            state,
            speeds: [0.0; 4],
            ticks: 0,
        })
    }

    fn time_s(&self) -> f64 {
        f64::from(self.ticks) * DT_S
    }

    fn step(&mut self) {
        let mut body = RigidBodyCoordinates::from(self.state);
        self.contacts.begin(&body);
        body = RigidBodyCoordinates::from(RigidBodyState {
            position_m: self.state.position_m + self.state.velocity_m_s * DT_S,
            q_wb: self.state.q_wb.plus(self.state.omega_rad_s * DT_S),
            ..self.state
        });
        self.contacts.finish(&mut body, DT_S);
        self.ticks += 1;
        let times = (self.time_s(), DT_S);
        self.contacts.crash(times, &mut body, &mut self.speeds);
        self.state = body.to_state().unwrap_or(self.state);
    }

    /// Steps until `is_over`, for a second at most; true if it was.
    fn step_until(&mut self, is_over: impl Fn(&Self) -> bool) -> bool {
        (0..1000).any(|_| {
            self.step();
            is_over(self)
        })
    }

    fn crashes(&self) -> Vec<Crash> {
        self.contacts
            .crash_log()
            .map(CrashLog::crashes)
            .unwrap_or_default()
    }

    /// The parts that are off, with what they weigh.
    fn loose(&self, airframe: &Airframe) -> Vec<(RigidBodyState, MassProperties)> {
        let own = self.contacts.breakage().into_iter();
        own.flat_map(Breakage::loose)
            .filter_map(|part| Some((part.state, props(airframe, part.rotor)?)))
            .collect()
    }
}

/// The mass properties of a rotor's propeller, or of the battery.
fn props(airframe: &Airframe, rotor: Option<usize>) -> Option<MassProperties> {
    let crash = airframe.crash.as_ref()?;
    let Some(number) = rotor else {
        return crash.battery.as_ref().map(|own| own.props);
    };
    let hub = airframe.rotors.get(number)?;
    let own = crash.propellers.as_ref()?;
    own.props((hub.position_m, hub.axis), 0.13)
}

/// The momentum, the angular momentum about the world's origin, and the energy of a body.
fn motion(state: &RigidBodyState, own: &MassProperties) -> [f64; 7] {
    let momentum = state.velocity_m_s * own.mass_kg();
    let spin = own.inertia_kg_m2() * state.omega_rad_s;
    let whole = state.position_m.cross(momentum) + state.q_wb.rotate(spin);
    let energy_j = 0.5 * (momentum.dot(state.velocity_m_s) + spin.dot(state.omega_rad_s));
    let ([px, py, pz], [lx, ly, lz]) = (momentum.to_array(), whole.to_array());
    [px, py, pz, lx, ly, lz, energy_j]
}

fn close(found: [f64; 7], wanted: [f64; 7], tolerance: f64) -> bool {
    found
        .into_iter()
        .zip(wanted)
        .all(|(a, b)| (a - b).abs() < tolerance)
}

/// An aircraft at `position_m` that moves at `velocity_m_s`, heading north.
fn coasting(position_m: [f64; 3], velocity_m_s: [f64; 3]) -> RigidBodyState {
    let level = Rotation::identity();
    RigidBodyState {
        velocity_m_s: Vec3::from_array(velocity_m_s),
        ..RigidBodyState::at_rest(Vec3::from_array(position_m), level)
    }
}

const WALL: &str =
    "building = { name = \"wall\", foot_m = [2.0, 0.0, 0.0], size_m = [1.0, 20.0, 9.0] }";

/// A blow's impulse is the momentum that the aircraft lost, and its energy the energy: it hits a wall
/// with one motor, bounces off and turns away.
#[test]
fn a_blow_is_the_momentum_and_the_energy_it_takes() -> Result<(), Failure> {
    let own = airframe(EXAMPLE)?;
    let places = around(&format!("breakable = false\n[[obstacles]]\n{WALL}\n"))?;
    let mut start = coasting([0.0, 0.0, -3.0], [4.0, 0.0, 0.5]);
    start.q_wb = Rotation::identity().plus(Vec3::new(0.0, 0.0, 0.7));
    let mut rig = Rig::new(&own, &places, start)?;
    assert_eq!(rig.contacts.breakage(), None);
    assert!(rig.step_until(|rig| !rig.crashes().is_empty()));
    let met_s = rig.time_s();
    rig.step();
    assert!(rig.state.velocity_m_s.x < 1.0, "{:?}", rig.state);
    let crashes = rig.crashes();
    let [crash] = crashes.as_slice() else {
        return Err(format!("one blow: {crashes:?}").into());
    };
    let named = (crash.part.as_str(), crash.against.as_deref(), crash.kind);
    assert_eq!(named, ("motor front left", Some("wall"), CrashKind::Impact));
    assert_eq!(crash.time_s.to_bits(), met_s.to_bits());
    let lost = (rig.state.velocity_m_s - start.velocity_m_s) * own.mass.mass_kg();
    assert!((crash.impulse_n_s - lost.norm()).abs() < 1e-9, "{crash:?}");
    let [before, after] = [&start, &rig.state].map(|state| motion(state, &own.mass));
    let ([.., before_j], [.., after_j]) = (before, after);
    // The solver takes the inertia at the attitude in which a step begins.
    assert!(
        (crash.energy_j - (before_j - after_j)).abs() < 1e-5,
        "{crash:?}"
    );
    assert!(crash.energy_j > 1.0);
    Ok(())
}

/// A post beside the X500's path that only its front right propeller reaches.
const POST: &str = "[[obstacles]]\npole = { name = \"post\", foot_m = [1.0, 0.3268, 0.0], height_m = 6.0, radius_m = 0.08 }\n";

/// The X500 as it passes the post, with propellers that take `breaks_j`, up to the step in which one
/// touches it. The front right one turns at `speed_rad_s`, and the others at 100 rad/s.
fn passing(breaks_j: f64, speed_rad_s: f64) -> Result<(Airframe, Rig), Failure> {
    let own = x500(breaks_j, 1e9)?;
    let mut rig = Rig::new(
        &own,
        &around(POST)?,
        coasting([0.0, 0.0, -3.0], [1.0, 0.0, 0.0]),
    )?;
    rig.speeds = [speed_rad_s, 100.0, 100.0, 100.0];
    if rig.step_until(|rig| rig.contacts.touches().count() > 0) {
        return Ok((own, rig));
    }
    Err("nothing touched the post".into())
}

/// The inertia that turns with a rotor of the X500, kg·m²: its propeller's and its motor's.
const TURNING_KG_M2: f64 = (725.0 + 50.0) * 1e-7;

/// Blades that strike stop, and give the aircraft at their hub the impulse that takes their angular
/// momentum from them at the post, Eq. (CRA-3): against the way they move there.
#[test]
fn a_strike_stops_the_rotor() -> Result<(), Failure> {
    let speed = 300.0;
    let (own, struck) = passing(1e9, speed)?;
    let (_, still) = passing(1e9, 0.0)?;
    assert_eq!(
        struck.speeds.map(f64::to_bits),
        [0.0, 100.0, 100.0, 100.0].map(f64::to_bits)
    );
    let given = (struck.state.velocity_m_s - still.state.velocity_m_s) * own.mass.mass_kg();
    // From the hub to the post, and the way that counterclockwise blades move there.
    let out = Vec3::<World>::new(1.0, 0.3268, 0.0)
        - Vec3::new(struck.state.position_m.x + 0.176_777, 0.176_777, 0.0);
    let way = Vec3::<World>::new(0.0, 0.0, -1.0).cross(out.normalized().ok_or("a way")?);
    assert!(
        (given.normalized().ok_or("a blow")?.dot(way) + 1.0).abs() < 1e-3,
        "{given:?}"
    );
    let reach_m = TURNING_KG_M2 * speed / given.norm();
    assert!((0.12..0.1301).contains(&reach_m), "{reach_m}");
    let arm = Vec3::<Body>::new(0.176_777, 0.176_777, -0.06) - own.mass.cg_m();
    let turned = struck.state.omega_rad_s - still.state.omega_rad_s;
    let along = struck.state.q_wb.inverse().rotate(given);
    let wanted = own.mass.inertia_inverse() * arm.cross(along);
    assert!((turned - wanted).norm() < 1e-6, "{turned:?} {wanted:?}");
    let [crash, rested] = [struck.crashes(), still.crashes()].map(|all| all.into_iter().next());
    let (crash, rested) = crash.zip(rested).ok_or("two entries")?;
    assert_eq!(
        (crash.part.as_str(), crash.kind),
        ("propeller 1 front right", CrashKind::Strike)
    );
    // Blades that stand still are struck as well.
    assert_eq!(rested.kind, CrashKind::Strike);
    let turning_j = 0.5 * TURNING_KG_M2 * speed * speed;
    let own_j = crash.energy_j - rested.energy_j;
    assert!(
        (own_j - turning_j).abs() < 1e-3 * turning_j,
        "{own_j} {turning_j}"
    );
    Ok(())
}

/// Close to its hub a blade is hit at half its radius at least, and one that turns the other way
/// throws the aircraft the other way.
#[test]
fn a_strike_near_the_hub_is_no_harder_than_at_half_the_radius() -> Result<(), Failure> {
    let own = x500(1e9, 1e9)?;
    let mut thrown = Vec::new();
    // Rotor 1 turns counterclockwise and rotor 3 clockwise. Each comes down on a thin post.
    for (rotor, east) in [(0, 0.176_777), (2, -0.176_777)] {
        let post = format!(
            "[[obstacles]]\npole = {{ name = \"post\", foot_m = [0.206777, {east}, 0.0], height_m = 1.0, radius_m = 0.002 }}\n"
        );
        let from = coasting([0.0, 0.0, -0.9], [0.0, 0.0, -0.5]);
        // Upside down, the disk comes first.
        let over = Rotation::identity().plus(Vec3::new(core::f64::consts::PI, 0.0, 0.0));
        let start = RigidBodyState {
            position_m: Vec3::new(0.0, 0.0, -1.2),
            velocity_m_s: -from.velocity_m_s,
            q_wb: over,
            ..from
        };
        let mirrored = if rotor == 0 { 2 } else { 0 };
        let mut rig = Rig::new(&own, &around(&post)?, start)?;
        *rig.speeds.get_mut(mirrored).ok_or("a rotor")? = 200.0;
        assert!(rig.step_until(|rig| rig.speeds.iter().sum::<f64>() < 1.0));
        thrown.push(rig.state.velocity_m_s * own.mass.mass_kg());
    }
    let wanted = TURNING_KG_M2 * 200.0 / 0.065;
    let sideways: Vec<f64> = thrown.iter().map(|given| given.y).collect();
    let [one, other] = sideways.as_slice() else {
        return Err("two strikes".into());
    };
    assert!((one.abs() - wanted).abs() < 0.02 * wanted, "{one} {wanted}");
    assert!((one + other).abs() < 1e-3 * wanted, "{one} {other}");
    Ok(())
}

/// The disks are where the rotors are, wherever the center of mass is: a crooked aircraft on the same
/// path meets the post in the same step.
#[test]
fn a_crooked_aircraft_strikes_where_its_rotors_are() -> Result<(), Failure> {
    let (_, straight) = passing(1e9, 0.0)?;
    let own = crooked(x500(1e9, 1e9)?)?;
    let mut start = coasting([0.0, 0.0, -3.0], [1.0, 0.0, 0.0]);
    start.position_m += start.q_wb.rotate(OFF_M);
    let mut rig = Rig::new(&own, &around(POST)?, start)?;
    assert!(rig.step_until(|rig| rig.contacts.touches().count() > 0));
    assert_eq!(rig.ticks, straight.ticks);
    Ok(())
}

/// The X500's parts in a world of their own, numbered from 3, and a hit 10 cm north of the hub of its
/// second rotor and 2 cm along its axis, while that turns at `speed_rad_s`.
struct Struck {
    own: Airframe,
    breakage: Breakage,
    log: CrashLog,
    world: ContactWorld,
    state: RigidBodyState,
    speeds: [f64; 4],
}

impl Struck {
    fn new(breaks_j: f64, speed_rad_s: f64) -> Result<Self, Failure> {
        let own = crooked(x500(breaks_j, 1e9)?)?;
        let mut world = ContactWorld::new();
        let aircraft = world.add_body(&own.mass, &[])?;
        let made = (&[TURNING_KG_M2; 4][..], Material::default());
        let breakage = Breakage::new(&mut world, (aircraft, &own), 3, made)?;
        let parts = (0..8).map(|number| format!("part {number}")).collect();
        let mut one = Self {
            own,
            breakage,
            log: CrashLog::new(parts, vec!["post".to_owned()]),
            world,
            state: coasting([1.0, 2.0, -3.0], [0.0; 3]),
            speeds: [7.0, speed_rad_s, 7.0, 7.0],
        };
        let hub = props(&one.own, Some(1)).ok_or("a propeller")?.cg_m() - one.own.mass.cg_m();
        let at_m = one.state.position_m + one.state.q_wb.rotate(hub) + Vec3::new(0.1, 0.0, -0.02);
        let hit = Hit {
            push: Push {
                part: 4,
                against: 0,
                impulse_n_s: Vec3::new(0.0, 0.0, 9.0),
                energy_j: 9.0,
            },
            at_m,
            approach_m_s: 9.0,
        };
        let noted = (0.5, &mut one.log);
        let hits = [hit].into_iter();
        one.breakage
            .strike(noted, hits, &mut one.state, &mut one.speeds);
        Ok(one)
    }
}

/// What a strike does, on an aircraft whose center of mass is off and at a point that is not in the
/// blades' plane: the blow is across the axis alone, and it is what the log tells, not the contact's.
#[test]
fn a_strike_is_the_blades_own_blow() -> Result<(), Failure> {
    let one = Struck::new(1e9, 200.0)?;
    let still = [7.0, 0.0, 7.0, 7.0];
    assert_eq!(one.speeds.map(f64::to_bits), still.map(f64::to_bits));
    // The second rotor turns counterclockwise, seen from above, so its blades go west in the north.
    let wanted = Vec3::<World>::new(0.0, TURNING_KG_M2 * 200.0 / 0.1, 0.0);
    let given = one.state.velocity_m_s * one.own.mass.mass_kg();
    assert!((given - wanted).norm() < 1e-12, "{given:?} {wanted:?}");
    let hub = props(&one.own, Some(1)).ok_or("a propeller")?.cg_m();
    let along = Vec3::<Body>::from_array(wanted.to_array());
    let turned = one.own.mass.inertia_inverse() * (hub - one.own.mass.cg_m()).cross(along);
    assert!((one.state.omega_rad_s - turned).norm() < 1e-9);
    let crashes = one.log.crashes();
    let [crash] = crashes.as_slice() else {
        return Err(format!("one strike: {crashes:?}").into());
    };
    assert!((crash.impulse_n_s - wanted.norm()).abs() < 1e-12);
    assert!((crash.energy_j - 0.5 * TURNING_KG_M2 * 200.0 * 200.0).abs() < 1e-12);
    let named = (crash.part.as_str(), crash.against.as_deref());
    assert_eq!(named, ("part 4", Some("post")));
    Ok(())
}

/// Blades whose tips go by at less than 0.2 m/s give no blow worth telling.
#[test]
fn blades_that_hardly_turn_strike_nothing() -> Result<(), Failure> {
    assert_eq!(Struck::new(1e9, 1.5)?.log.crashes().len(), 0);
    assert_eq!(Struck::new(1e9, 1.6)?.log.crashes().len(), 1);
    Ok(())
}

/// The part that comes off is the one that was struck.
#[test]
fn the_propeller_that_was_struck_comes_off() -> Result<(), Failure> {
    let mut one = Struck::new(1.0, 200.0)?;
    let noted = (0.5, &mut one.log);
    one.breakage.shed(noted, &mut one.world, &mut one.state);
    let off: Vec<_> = one.breakage.loose().map(|part| part.rotor).collect();
    assert_eq!(off, [Some(1)]);
    let crashes = one.log.crashes();
    let last = crashes.last().ok_or("a loss")?;
    assert_eq!((last.kind, last.part.as_str()), (CrashKind::Loss, "part 4"));
    Ok(())
}

/// Each strike takes its share of what a propeller can bear, Eq. (CRA-4), and at the last it comes off.
/// The two together keep the momentum, the angular momentum and the energy, Eq. (CRA-6).
#[test]
fn a_propeller_breaks_when_it_has_taken_enough() -> Result<(), Failure> {
    let speed = 200.0;
    let strike_j = 0.5 * TURNING_KG_M2 * speed * speed;
    let (own, mut rig) = passing(1.9 * strike_j, speed)?;
    let (_, mut whole) = passing(1e9, speed)?;
    let left = |one: &Rig| one.contacts.breakage().map(Breakage::left);
    let [first, second, ..] = left(&rig).ok_or("what is left")?;
    assert!((first - 0.9 / 1.9).abs() < 1e-9, "{first}");
    assert_eq!(second.to_bits(), 1.0_f64.to_bits());
    assert_eq!(rig.state, whole.state);
    for twin in [&mut rig, &mut whole] {
        twin.speeds = [speed, 0.0, 0.0, 0.0];
        assert!(twin.step_until(|one| one.speeds.iter().sum::<f64>() < 1.0));
    }
    assert_eq!(
        left(&rig).map(|shares| shares.map(f64::to_bits)[0]),
        Some(0)
    );
    let loose = rig.loose(&own);
    let [(state, part)] = loose.as_slice() else {
        return Err(format!("one part: {loose:?}").into());
    };
    let rest = rig.contacts.breakage().ok_or("what is left")?.props();
    assert!((rest.mass_kg() - (own.mass.mass_kg() - part.mass_kg())).abs() < 1e-12);
    let [aircraft, blades] = [motion(&rig.state, rest), motion(state, part)];
    let mut sum = aircraft;
    for (total, more) in sum.iter_mut().zip(blades) {
        *total += more;
    }
    assert!(
        close(sum, motion(&whole.state, &own.mass), 1e-12),
        "{sum:?}"
    );
    let crashes = rig.crashes();
    let last = crashes.last().ok_or("a loss")?;
    let named = (last.kind, last.part.as_str(), last.against.as_deref());
    assert_eq!(named, (CrashKind::Loss, "propeller 1 front right", None));
    assert!((last.energy_j - 2.0 * strike_j).abs() < 1e-9, "{last:?}");
    let blow = TURNING_KG_M2 * speed / 0.13;
    assert!(
        (1.8 * blow..2.2 * blow).contains(&last.impulse_n_s),
        "{last:?} {blow}"
    );
    Ok(())
}

/// What came off is a body of its own: the aircraft flies on through it, and the post no longer stops the
/// disk that is gone.
#[test]
fn a_lost_propeller_is_gone() -> Result<(), Failure> {
    let (own, mut rig) = passing(1.0, 300.0)?;
    assert_eq!(rig.loose(&own).len(), 1);
    let before = rig.state.velocity_m_s;
    let entries = rig.crashes().len();
    for _ in 0..100 {
        rig.step();
        assert_eq!(rig.state.velocity_m_s, before, "{}", rig.ticks);
    }
    assert_eq!(rig.crashes().len(), entries);
    let falling = rig.loose(&own);
    let (state, _) = falling.first().ok_or("a part")?;
    // It fell for a tenth of a second.
    assert!((state.velocity_m_s.z - 0.98).abs() < 0.1, "{state:?}");
    Ok(())
}

/// The battery of the X500 on a strap that holds 2 N·s, in a world of its own.
struct Strap {
    world: ContactWorld,
    breakage: Breakage,
    log: CrashLog,
    state: RigidBodyState,
    whole: MassProperties,
}

impl Strap {
    fn new() -> Result<Self, Failure> {
        let own = x500(1e9, 2.0)?;
        let mut world = ContactWorld::new();
        let aircraft = world.add_body(&own.mass, &[])?;
        let made = (&[TURNING_KG_M2; 4][..], Material::default());
        let breakage = Breakage::new(&mut world, (aircraft, &own), 0, made)?;
        Ok(Self {
            world,
            breakage,
            log: CrashLog::new(vec![String::new(); 5], Vec::new()),
            state: coasting([1.0, 2.0, -3.0], [0.0; 3]),
            whole: own.mass,
        })
    }

    /// A step in which contacts change the velocity by `by_m_s` to the north; true if the battery came
    /// off.
    fn jolt(&mut self, by_m_s: f64) -> bool {
        let free = self.state;
        self.state.velocity_m_s.x += by_m_s;
        self.breakage.jolt(&free, &self.state, DT_S);
        let noted = (0.5, &mut self.log);
        self.breakage.shed(noted, &mut self.world, &mut self.state);
        self.breakage.has_lost_battery()
    }
}

/// The strap adds up what it gives the battery and forgets it within 20 ms, Eq. (CRA-5).
#[test]
fn a_strap_holds_a_slow_push_and_not_a_jolt() -> Result<(), Failure> {
    // 480 g at 4.1 m/s: 1.968 N·s, and at 0.5 m/s 0.24 N·s.
    let mut own = Strap::new()?;
    assert!(!own.jolt(4.1));
    let once = state_hash(&own.breakage);
    assert!(!own.jolt(0.0));
    assert_ne!(state_hash(&own.breakage), once);
    assert!(own.jolt(0.5));
    let loose: Vec<_> = own.breakage.loose().collect();
    assert_eq!(loose.first().map(|part| part.rotor), Some(None));
    assert!((own.breakage.props().mass_kg() - (own.whole.mass_kg() - 0.48)).abs() < 1e-12);
    let crashes = own.log.crashes();
    let [loss] = crashes.as_slice() else {
        return Err(format!("one loss: {crashes:?}").into());
    };
    let held = 1.968 * libm::exp(-0.002 / STRAP_S) + 0.24;
    assert!((loss.impulse_n_s - held).abs() < 1e-9, "{loss:?} {held}");
    assert!((loss.energy_j - 0.5 * held * held / 0.48).abs() < 1e-9);
    // It is gone, and does not come off again.
    assert!(own.jolt(9.0));
    assert_eq!(own.log.crashes().len(), 1);
    // The same push over a tenth of a second does not free it.
    let mut slow = Strap::new()?;
    assert!((0..100).all(|_| !slow.jolt(0.1)));
    // Pushed the other way, it takes back what it gave.
    let mut shaken = Strap::new()?;
    assert!(!shaken.jolt(4.1) && !shaken.jolt(-4.1) && !shaken.jolt(4.1));
    Ok(())
}

/// What counts is how the battery moves where it is, not how the center of mass does: a jerk about
/// that alone can free it.
#[test]
fn a_jerk_frees_a_battery_off_center() -> Result<(), Failure> {
    let own = crooked(x500(1e9, 0.0)?)?;
    let mut world = ContactWorld::new();
    let aircraft = world.add_body(&own.mass, &[])?;
    let made = (&[TURNING_KG_M2; 4][..], Material::default());
    let mut breakage = Breakage::new(&mut world, (aircraft, &own), 0, made)?;
    let mut log = CrashLog::new(vec![String::new(); 5], Vec::new());
    let free = coasting([1.0, 2.0, -3.0], [0.0; 3]);
    let omega = Vec3::<Body>::new(1.0, -2.0, 3.0);
    let mut state = RigidBodyState {
        omega_rad_s: omega,
        ..free
    };
    breakage.jolt(&free, &state, DT_S);
    breakage.shed((0.5, &mut log), &mut world, &mut state);
    let battery = props(&own, None).ok_or("a battery")?;
    let wanted = omega.cross(battery.cg_m() - own.mass.cg_m()).norm() * battery.mass_kg();
    let crashes = log.crashes();
    let loss = crashes.first().ok_or("a loss")?;
    assert!((loss.impulse_n_s - wanted).abs() < 1e-12, "{loss:?}");
    Ok(())
}

/// The battery comes off where it sits, with the speed it has there, and the two together keep what they
/// had, Eq. (CRA-6).
#[test]
fn a_battery_takes_its_momentum_with_it() -> Result<(), Failure> {
    let mut own = Strap::new()?;
    own.state.omega_rad_s = Vec3::new(3.0, -7.0, 2.0);
    own.state.q_wb = Rotation::identity().plus(Vec3::new(0.4, 0.2, -1.0));
    assert!(own.jolt(5.0));
    let part = own.breakage.loose().next().ok_or("a battery")?;
    let battery = props(&x500(1.0, 1.0)?, None).ok_or("a battery")?;
    let mut sum = motion(&own.state, own.breakage.props());
    for (total, more) in sum.iter_mut().zip(motion(&part.state, &battery)) {
        *total += more;
    }
    let mut whole = own.state;
    let by_m = own.whole.cg_m() - own.breakage.props().cg_m();
    let arm = whole.q_wb.rotate(by_m);
    whole.position_m += arm;
    whole.velocity_m_s += whole.q_wb.rotate(whole.omega_rad_s).cross(arm);
    assert!((whole.position_m - Vec3::new(1.0, 2.0, -3.0)).norm() < 1e-12);
    assert!((whole.velocity_m_s - Vec3::new(5.0, 0.0, 0.0)).norm() < 1e-12);
    assert!(close(sum, motion(&whole, &own.whole), 1e-12), "{sum:?}");
    let from_cg = whole.q_wb.rotate(battery.cg_m() - own.whole.cg_m());
    assert!((part.state.position_m - whole.position_m - from_cg).norm() < 1e-12);
    Ok(())
}

/// A push of 1 N·s and 2 J of part 0 on thing 1.
const PUSH: Push = Push {
    part: 0,
    against: 1,
    impulse_n_s: Vec3::new(1.0, 0.0, 0.0),
    energy_j: 2.0,
};

fn named_log() -> CrashLog {
    let names = |all: [&str; 2]| all.map(str::to_owned).to_vec();
    CrashLog::new(names(["arm", "leg"]), names(["oak", "shed"]))
}

/// What a part does to one thing within 50 ms after they meet is one blow; anything later, or of
/// another part or on another thing, is another.
#[test]
fn a_blow_lasts_fifty_milliseconds() {
    let mut log = named_log();
    let fast = 2.0 * LEAST_BLOW_M_S;
    let up = Push {
        impulse_n_s: Vec3::new(0.0, 1.0, 0.0),
        ..PUSH
    };
    log.note(1.0, &PUSH, CrashKind::Impact, fast);
    log.note(1.0 + 0.9 * BLOW_S, &up, CrashKind::Impact, 0.0);
    log.note(1.01, &Push { part: 1, ..PUSH }, CrashKind::Impact, fast);
    log.note(1.02, &Push { against: 0, ..PUSH }, CrashKind::Impact, fast);
    log.note(1.0 + 1.1 * BLOW_S, &PUSH, CrashKind::Impact, fast);
    let found: Vec<String> = log.crashes().iter().map(Crash::to_string).collect();
    let wanted = [
        "1.000 s: arm hit shed: 1.414 N·s, 4.000 J",
        "1.010 s: leg hit shed: 1.000 N·s, 2.000 J",
        "1.020 s: arm hit oak: 1.000 N·s, 2.000 J",
        "1.055 s: arm hit shed: 1.000 N·s, 2.000 J",
    ];
    assert_eq!(found, wanted);
}

/// Something that rests on the aircraft, or creeps up to it, is no blow. A strike makes the blow that
/// lasts one of its own kind, and a loss is always kept.
#[test]
fn what_is_a_blow() {
    let mut log = named_log();
    log.note(1.0, &PUSH, CrashKind::Impact, 0.99 * LEAST_BLOW_M_S);
    assert!(log.crashes().is_empty());
    let empty = state_hash(&log);
    log.note(1.1, &PUSH, CrashKind::Impact, LEAST_BLOW_M_S);
    log.note(1.11, &PUSH, CrashKind::Strike, 0.0);
    log.note(1.12, &PUSH, CrashKind::Impact, 0.0);
    log.lose(1.13, 1, (Vec3::new(0.0, 3.0, 4.0), 7.0));
    let found: Vec<String> = log.crashes().iter().map(Crash::to_string).collect();
    let wanted = [
        "1.100 s: arm struck shed: 3.000 N·s, 6.000 J",
        "1.130 s: leg came off: 5.000 N·s, 7.000 J",
    ];
    assert_eq!(found, wanted);
    assert_ne!(state_hash(&log), empty);
    let kinds = [CrashKind::Impact, CrashKind::Strike, CrashKind::Loss].map(CrashKind::name);
    assert_eq!(kinds, ["impact", "strike", "loss"]);
}

/// The log is full at 128 entries, and says how many it left out.
#[test]
fn a_full_log_counts_the_rest() {
    let mut log = named_log();
    for _ in 0..MAX_CRASHES {
        log.lose(1.0, 0, (Vec3::zero(), 1.0));
    }
    assert_eq!((log.crashes().len(), log.dropped()), (128, 0));
    log.lose(1.0, 0, (Vec3::zero(), 1.0));
    log.note(2.0, &PUSH, CrashKind::Impact, 1.0);
    assert_eq!((log.crashes().len(), log.dropped()), (128, 2));
}

/// The rope stays tied where it was when the battery comes off and the center of mass moves.
#[test]
fn a_rope_stays_where_it_is_tied() -> Result<(), Failure> {
    let text = "[payload]\nmass_kg = 0.3\nrope_m = 1.0\nhook_m = [0.1, 0.0, 0.05]\n";
    let places = around(&format!("[[obstacles]]\n{WALL}\n{text}"))?;
    let payload = places.payload.as_ref().ok_or("a load")?;
    let start = coasting([0.0, 0.0, -3.0], [6.0, 0.0, 0.0]);
    let flying = |holds_n_s: f64| -> Result<(Airframe, Rig), Failure> {
        let own = crooked(x500(1e9, holds_n_s)?)?;
        let mut rig = Rig::new(&own, &places, start)?;
        rig.contacts.hang(&start, payload)?;
        Ok((own, rig))
    };
    let (own, mut lost) = flying(0.5)?;
    let (_, mut kept) = flying(1e9)?;
    assert!(lost.step_until(|rig| !rig.loose(&own).is_empty()));
    for _ in 0..lost.ticks {
        kept.step();
    }
    assert!(kept.loose(&own).is_empty());
    let swing = |rig: &Rig| rig.contacts.load().map(|load| load.swing_deg(&rig.state));
    let (one, other) = swing(&lost).zip(swing(&kept)).ok_or("two loads")?;
    assert!(one > 1.0 && (one - other).abs() < 1e-9, "{one} {other}");
    // From the hook, where the scenario puts it on the airframe, to the load.
    let hook =
        Vec3::<Body>::new(0.1, 0.0, 0.05) - kept.contacts.breakage().ok_or("parts")?.props().cg_m();
    let top = kept.state.position_m + kept.state.q_wb.rotate(hook);
    let rope = kept.contacts.load().ok_or("a load")?.state().position_m - top;
    let lean = libm::atan2(libm::hypot(rope.x, rope.y), rope.z).to_degrees();
    assert!((other - lean).abs() < 1e-9, "{other} {lean}");
    Ok(())
}

/// Without its battery an aircraft is as light as what is left of it, its loads act about the new
/// center of mass, and its motors have no supply.
#[test]
fn an_aircraft_flies_on_as_what_is_left() -> Result<(), Failure> {
    let own = x500(1e9, 2.0)?;
    let tier = Some(RotorTier::Coefficients);
    let whole: VehiclePlant<4> = VehiclePlant::from_airframe(&own, tier, sea_level(), 1000)?;
    let mut strap = Strap::new()?;
    let mut left = whole.clone();
    left.lose(&strap.breakage);
    assert_eq!(left, whole);
    assert!(strap.jolt(5.0));
    left.lose(&strap.breakage);
    assert_eq!(left.props(), strap.breakage.props());
    assert!(whole.power().connected() && !left.power().connected());
    let mut fast = [MotorSpeed::default(); 4];
    for (own_speed, speed_rad_s) in fast.iter_mut().zip([500.0, 600.0, 550.0, 450.0]) {
        *own_speed = MotorSpeed { speed_rad_s };
    }
    let y = PlantState {
        body: RigidBodyCoordinates::from(coasting([0.0, 0.0, -9.0], [3.0, 1.0, 2.0])),
        power: PowerState {
            speeds: fast,
            ..PowerState::default()
        },
        inflow: left.hover_inflow(&[0.0; 4]),
    };
    let (before, after) = whole.loads(&y).zip(left.loads(&y)).ok_or("loads")?;
    // The hubs are a little higher, which the ground effect notices.
    let changed = before.loads.force_w - after.loads.force_w;
    assert!(changed.norm() < 1e-6, "{changed:?}");
    // Level, so body axes are the world's.
    let force = Vec3::<Body>::from_array(before.loads.force_w.to_array());
    let by_m = left.props().cg_m() - whole.props().cg_m();
    let wanted = before.loads.moment_b - by_m.cross(force);
    let off = after.loads.moment_b - wanted;
    assert!(by_m.norm() > 0.005 && off.norm() < 1e-6, "{off:?}");
    Ok(())
}
