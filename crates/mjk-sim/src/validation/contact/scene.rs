//! Bodies with nothing but their weight, on ground and on ropes.

use mjk_contact::{
    BodyId, ContactWorld, Fixture, Joint, JointEnd, Material, SceneError, Shape, SolveReport,
};
use mjk_dynamics::mass::MassProperties;
use mjk_dynamics::{
    Integrator, LoadModel, Loads, RigidBodyCoordinates, RigidBodyState, RigidBodySystem, Rkmk4,
};
use mjk_env::gravity::G0_M_S2;
use mjk_math::{Body, Mat3, Part, Rotation, Vec3, World};

use super::{ContactStudyError, STEP_S};

/// A body's weight, in whichever direction, N.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Weight(Vec3<World>);

impl LoadModel for Weight {
    fn loads(&self, _: f64, _: &RigidBodyState, _: &MassProperties) -> Loads {
        Loads {
            force_w: self.0,
            moment_b: Vec3::zero(),
        }
    }
}

/// A body of a scene.
#[derive(Clone, Debug, PartialEq)]
pub struct Member {
    body: BodyId,
    props: MassProperties,
    /// Where it is, and how it moves.
    pub state: RigidBodyState,
}

impl Member {
    /// Its speed, m/s.
    #[must_use]
    pub fn speed_m_s(&self) -> f64 {
        self.state.velocity_m_s.norm()
    }

    /// The energy of its motion, J.
    #[must_use]
    pub fn moving_j(&self) -> f64 {
        self.state.kinetic_energy_j(&self.props)
    }
}

/// Bodies and what holds them.
#[derive(Clone, Debug)]
pub struct Scene {
    world: ContactWorld,
    /// The bodies, in the order they were added.
    pub bodies: Vec<Member>,
    /// The weight of each, N: they are all of 1 kg.
    weight_n: Vec3<World>,
}

/// `shape` around a body's center.
const fn centered(shape: Shape) -> Fixture {
    Fixture {
        shape,
        position_m: Vec3::zero(),
        q_bp: Rotation::identity(),
    }
}

impl Scene {
    /// Nothing, in standard gravity.
    #[must_use]
    pub fn new() -> Self {
        Self {
            world: ContactWorld::new(),
            bodies: Vec::new(),
            weight_n: Vec3::new(0.0, 0.0, G0_M_S2),
        }
    }

    /// Flat ground of `surface` at height 0, which falls off by `slope_rad` along the first axis:
    /// it is gravity that leans, and the ground that stays level.
    #[must_use]
    pub fn on_ground(surface: Material, slope_rad: f64) -> Self {
        let mut scene = Self::new();
        let level = (Vec3::zero(), Rotation::<World, Part>::identity());
        scene.world.add_fixed(Shape::HalfSpace, level, surface);
        let lean = Vec3::new(libm::sin(slope_rad), 0.0, libm::cos(slope_rad));
        scene.weight_n = lean * G0_M_S2;
        scene
    }

    fn add(
        &mut self,
        props: MassProperties,
        shapes: &[(Fixture, Material)],
        place_m: Vec3<World>,
    ) -> Result<BodyId, SceneError> {
        let body = self.world.add_body(&props, shapes)?;
        let state = RigidBodyState::at_rest(place_m, Rotation::identity());
        self.bodies.push(Member { body, props, state });
        Ok(body)
    }

    /// Adds a solid cube of 1 kg with half its side `half_m`, at rest at `place_m`.
    ///
    /// # Errors
    ///
    /// [`ContactStudyError`] if it is not usable, or one too many.
    pub fn add_cube(
        &mut self,
        half_m: f64,
        surface: Material,
        place_m: Vec3<World>,
    ) -> Result<(), ContactStudyError> {
        let moment = 2.0 / 3.0 * half_m * half_m;
        let shape = centered(Shape::cuboid([half_m; 3])?);
        self.add(mass_properties([moment; 3])?, &[(shape, surface)], place_m)?;
        Ok(())
    }

    /// Adds a solid ball of 1 kg, at rest at `place_m`.
    ///
    /// # Errors
    ///
    /// [`ContactStudyError`] if it is not usable, or one too many.
    pub fn add_ball(
        &mut self,
        radius_m: f64,
        surface: Material,
        place_m: Vec3<World>,
    ) -> Result<BodyId, ContactStudyError> {
        let moment = 0.4 * radius_m * radius_m;
        let shape = centered(Shape::sphere(radius_m)?);
        Ok(self.add(mass_properties([moment; 3])?, &[(shape, surface)], place_m)?)
    }

    /// Adds a weight of 1 kg that touches nothing, at rest at `place_m`.
    ///
    /// # Errors
    ///
    /// [`ContactStudyError`] if it is one too many.
    pub fn add_weight(&mut self, place_m: Vec3<World>) -> Result<BodyId, ContactStudyError> {
        Ok(self.add(mass_properties([1e-6; 3])?, &[], place_m)?)
    }

    /// Adds a thin uniform rod of 1 kg, whose top end the ball joint `from` holds, turned by
    /// `angle_rad` from hanging down.
    ///
    /// # Errors
    ///
    /// [`ContactStudyError`] if it is not usable, or one too many.
    pub fn add_rod(
        &mut self,
        (from, top_m): (JointEnd, Vec3<World>),
        length_m: f64,
        angle_rad: f64,
    ) -> Result<BodyId, ContactStudyError> {
        let across = length_m * length_m / 12.0;
        let q_wb = Rotation::<World, Body>::identity().plus(Vec3::new(0.0, angle_rad, 0.0));
        let half_m = Vec3::new(0.0, 0.0, 0.5 * length_m);
        let props = mass_properties([across, across, 1e-6])?;
        let body = self.add(props, &[], top_m + q_wb.rotate(half_m))?;
        if let Some(own) = self.bodies.last_mut() {
            own.state.q_wb = q_wb;
        }
        let top = JointEnd {
            body: Some(body),
            at_m: -half_m,
        };
        self.world.add_joint([from, top], Joint::Ball)?;
        Ok(body)
    }

    /// Ties the middle of `body` to the point `from_m` of the world.
    ///
    /// # Errors
    ///
    /// [`ContactStudyError`] if it is one rope too many.
    pub fn tie(
        &mut self,
        body: BodyId,
        from_m: Vec3<World>,
        length_m: f64,
    ) -> Result<(), ContactStudyError> {
        let middle = JointEnd {
            body: Some(body),
            at_m: Vec3::zero(),
        };
        self.world
            .add_joint([on_world(from_m), middle], Joint::Rope { length_m })?;
        Ok(())
    }

    /// One step of the engine: each body's own, with the integrator the aircraft use, and then the
    /// impulses.
    pub fn step(&mut self) -> SolveReport {
        let loads = Weight(self.weight_n);
        for own in &self.bodies {
            let falling = RigidBodySystem {
                props: own.props,
                loads,
            };
            let start = RigidBodyCoordinates::from(own.state);
            let free = Rkmk4.step(&falling, 0.0, &start, STEP_S).to_state();
            self.world
                .place(own.body, &own.state, &free.unwrap_or(own.state));
        }
        let report = self.world.solve(STEP_S);
        for own in &mut self.bodies {
            own.state = self.world.state(own.body).unwrap_or(own.state);
        }
        report
    }

    /// The greatest speed of a body, m/s.
    #[must_use]
    pub fn fastest_m_s(&self) -> f64 {
        self.bodies
            .iter()
            .map(Member::speed_m_s)
            .fold(0.0, f64::max)
    }

    /// The kinetic energy of all bodies, and that of their height above the origin, J.
    #[must_use]
    pub fn energy_j(&self) -> f64 {
        let own = self.bodies.iter();
        own.map(|own| own.moving_j() - self.weight_n.dot(own.state.position_m))
            .sum()
    }

    /// How hard the ground pushes up, N.
    #[must_use]
    pub fn ground_n(&self) -> f64 {
        let touches = self.world.touches().filter(|touch| touch.first.is_none());
        -touches.map(|touch| touch.impulse_n_s.z).sum::<f64>() / STEP_S
    }
}

impl Default for Scene {
    fn default() -> Self {
        Self::new()
    }
}

/// A body of 1 kg with the moments `inertia_kg_m2` about its axes.
fn mass_properties(inertia_kg_m2: [f64; 3]) -> Result<MassProperties, ContactStudyError> {
    let inertia = Mat3::from_diagonal(inertia_kg_m2);
    MassProperties::new(1.0, Vec3::zero(), inertia).map_err(ContactStudyError::Mass)
}

/// A point of the world, m.
#[must_use]
pub const fn on_world(at_m: Vec3<World>) -> JointEnd {
    JointEnd {
        body: None,
        at_m: Vec3::new(at_m.x, at_m.y, at_m.z),
    }
}
