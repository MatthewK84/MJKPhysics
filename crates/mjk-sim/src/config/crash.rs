//! The `[crash]` table of an airframe ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)):
//! what breaks off it, and when.

use mjk_contact::{Fixture, Shape, Spring};
use mjk_core::{EngineError, FieldPath};
use mjk_dynamics::mass::MassProperties;
use mjk_math::{Body, Mat3, Part, Rotation, Vec3};
use serde::{Deserialize, Serialize};

use super::airframe::Airframe;
use super::drive::turns_inertia;
use super::parameter::{Parameter, Resolver};
use super::units::Quantity;
use super::units::quantities::{
    DAMPING_N_S_M, ENERGY_J, IMPULSE_N_S, LENGTH_M, MASS_KG, STIFFNESS_N_M,
};

/// The corners of the prism that a propeller's disk is for what it touches.
const DISK_CORNERS: u32 = 12;

/// A `[crash]` table as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct CrashConfig {
    /// The propellers; they touch nothing if absent.
    pub propellers: Option<LoosePropellersConfig>,
    /// The battery; it stays on if absent.
    pub battery: Option<LooseBatteryConfig>,
}

/// How the propellers break, as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LoosePropellersConfig {
    /// The mass of one.
    pub mass: Parameter<f64>,
    /// How thick the disk is that its blades sweep.
    pub thickness: Parameter<f64>,
    /// How stiff the blades are where something touches them.
    pub stiffness: Parameter<f64>,
    /// How they are damped there.
    pub damping: Parameter<f64>,
    /// The energy of the strikes that break it off.
    pub breaks_at: Parameter<f64>,
}

/// How the battery comes off, as written.
#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct LooseBatteryConfig {
    /// Its mass.
    pub mass: Parameter<f64>,
    /// Its center from the airframe's reference point, body axes.
    pub position: Parameter<[f64; 3]>,
    /// Its edge lengths along the body axes.
    pub size: Parameter<[f64; 3]>,
    /// The largest impulse that its strap gives it.
    pub holds: Parameter<f64>,
}

/// How an airframe's propellers break.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoosePropellers {
    /// The mass of one, kg.
    pub mass_kg: f64,
    /// Half the thickness of its disk, m.
    pub half_m: f64,
    /// How its blades give way.
    pub spring: Spring,
    /// The energy of the strikes that break it off, J.
    pub breaks_j: f64,
}

/// How an airframe's battery comes off.
#[derive(Clone, Debug, PartialEq)]
pub struct LooseBattery {
    /// Its mass, center of mass from the airframe's reference point, and inertia.
    pub props: MassProperties,
    /// Its shape about its center.
    pub shape: Shape,
    /// The largest impulse that its strap gives it, N·s.
    pub holds_n_s: f64,
}

/// What breaks off an airframe.
#[derive(Clone, Debug, PartialEq)]
pub struct Crash {
    /// The propellers, if they touch anything.
    pub propellers: Option<LoosePropellers>,
    /// The battery, if it comes off.
    pub battery: Option<LooseBattery>,
}

/// The rotation from body axes to a disk's: its z axis is `axis_b`.
fn disk_axes(axis_b: Vec3<Body>) -> Rotation<Body, Part> {
    let up = Vec3::<Body>::new(0.0, 0.0, 1.0);
    let across = up.cross(axis_b);
    let turn = across.normalized().map_or_else(Vec3::zero, |axis| {
        axis * libm::atan2(across.norm(), up.dot(axis_b))
    });
    let turned = Rotation::<Body, Body>::identity().plus(turn);
    Rotation::from_unit_quat(turned.unit_quat())
}

impl LoosePropellers {
    /// The disk that blades of `radius_m` sweep about a hub at `hub_m`, across `axis_b`: a prism, whose
    /// corners are on the circle of the tips.
    ///
    /// # Errors
    ///
    /// [`mjk_contact::ShapeError`] if the disk has no size.
    pub fn disk(
        &self,
        (hub_m, axis_b): (Vec3<Body>, Vec3<Body>),
        radius_m: f64,
    ) -> Result<Fixture, mjk_contact::ShapeError> {
        let corners = (0..DISK_CORNERS).flat_map(|corner| {
            let angle = core::f64::consts::TAU * f64::from(corner) / f64::from(DISK_CORNERS);
            let (x, y) = (radius_m * libm::cos(angle), radius_m * libm::sin(angle));
            [self.half_m, -self.half_m].map(|z| Vec3::new(x, y, z))
        });
        let corners: Vec<Vec3<Part>> = corners.collect();
        Ok(Fixture {
            shape: Shape::hull(&corners)?,
            position_m: hub_m,
            q_bp: disk_axes(axis_b),
        })
    }

    /// The mass properties of a propeller with blades of `radius_m` at `hub_m` that turns about
    /// `axis_b`: a slender rod's, averaged over a turn, Eq. (CRA-7). None if it has no size.
    #[must_use]
    pub fn props(
        &self,
        (hub_m, axis_b): (Vec3<Body>, Vec3<Body>),
        radius_m: f64,
    ) -> Option<MassProperties> {
        let across = self.mass_kg * radius_m * radius_m / 6.0;
        let both = Mat3::from_diagonal([across; 3]);
        let inertia = both + Mat3::outer(axis_b, axis_b) * across;
        MassProperties::new(self.mass_kg, hub_m, inertia).ok()
    }
}

/// A value that must be more than 0.
fn positive(
    resolver: &mut Resolver<'_>,
    path: &FieldPath,
    given: &Parameter<f64>,
    quantity: Quantity,
) -> Result<f64, EngineError> {
    let value = resolver.si(path, given, quantity)?;
    if value > 0.0 {
        return Ok(value);
    }
    Err(resolver.error(path.key("value"), "must be positive"))
}

impl LoosePropellersConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<LoosePropellers, EngineError> {
        let mass_kg = positive(resolver, &path.key("mass"), &self.mass, MASS_KG)?;
        let thickness_m = positive(resolver, &path.key("thickness"), &self.thickness, LENGTH_M)?;
        Ok(LoosePropellers {
            mass_kg,
            half_m: 0.5 * thickness_m,
            spring: Spring {
                stiffness_n_m: positive(
                    resolver,
                    &path.key("stiffness"),
                    &self.stiffness,
                    STIFFNESS_N_M,
                )?,
                damping_n_s_m: positive(
                    resolver,
                    &path.key("damping"),
                    &self.damping,
                    DAMPING_N_S_M,
                )?,
            },
            breaks_j: positive(resolver, &path.key("breaks_at"), &self.breaks_at, ENERGY_J)?,
        })
    }
}

impl LooseBatteryConfig {
    fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<LooseBattery, EngineError> {
        let mass_kg = positive(resolver, &path.key("mass"), &self.mass, MASS_KG)?;
        let position_m = resolver.si(&path.key("position"), &self.position, LENGTH_M)?;
        let size_path = path.key("size");
        let size_m = resolver.si(&size_path, &self.size, LENGTH_M)?;
        let shape = Shape::cuboid(size_m.map(|side| 0.5 * side))
            .map_err(|error| resolver.error(size_path.clone(), error.to_string()))?;
        let [x, y, z] = size_m.map(|side| side * side * mass_kg / 12.0);
        let inertia = Mat3::from_diagonal([y + z, x + z, x + y]);
        let props = MassProperties::new(mass_kg, Vec3::from_array(position_m), inertia)
            .map_err(|error| resolver.error(size_path, error.to_string()))?;
        Ok(LooseBattery {
            props,
            shape,
            holds_n_s: positive(resolver, &path.key("holds"), &self.holds, IMPULSE_N_S)?,
        })
    }
}

impl CrashConfig {
    /// What breaks off, in SI units.
    ///
    /// # Errors
    ///
    /// [`EngineError::Config`] naming the field at fault: a value that is not positive.
    pub fn resolve(
        &self,
        resolver: &mut Resolver<'_>,
        path: &FieldPath,
    ) -> Result<Crash, EngineError> {
        let propellers = self.propellers.as_ref();
        let propellers = propellers.map(|own| own.resolve(resolver, &path.key("propellers")));
        let battery = self.battery.as_ref();
        let battery = battery.map(|own| own.resolve(resolver, &path.key("battery")));
        Ok(Crash {
            propellers: propellers.transpose()?,
            battery: battery.transpose()?,
        })
    }
}

/// The tip radius of each rotor's propeller, with where it is and its axis.
pub(crate) fn disks(airframe: &Airframe) -> impl Iterator<Item = ((Vec3<Body>, Vec3<Body>), f64)> {
    airframe.rotors.iter().map(|rotor| {
        let propeller = airframe.propellers.get(&rotor.propeller);
        let radius_m = propeller.map_or(0.0, |own| 0.5 * own.diameter_m);
        ((rotor.position_m, rotor.axis), radius_m)
    })
}

/// Refuses parts that the airframe does not have: what is left without them must be a body.
pub(super) fn check_crash(resolver: &Resolver<'_>, airframe: &Airframe) -> Result<(), EngineError> {
    let Some(crash) = &airframe.crash else {
        return Ok(());
    };
    let path = FieldPath::root().key("crash");
    if crash.battery.is_some() && airframe.battery.is_none() {
        let reason = "the airframe has no [battery] to lose";
        return Err(resolver.error(path.key("battery"), reason));
    }
    let turns = |rotor| turns_inertia(airframe, rotor);
    if crash.propellers.is_some() && !airframe.rotors.iter().all(turns) {
        let reason = "every rotor needs an inertia, which gives its strikes their energy";
        return Err(resolver.error(path.key("propellers"), reason));
    }
    let blades = crash.propellers.iter().flat_map(|own| {
        let placed = disks(airframe).filter_map(|(hub, radius_m)| own.props(hub, radius_m));
        placed.map(|props| ("propellers", props))
    });
    let battery = crash.battery.iter().map(|own| ("battery", own.props));
    let mut left = airframe.mass;
    for (name, part) in blades.chain(battery) {
        left = left.without(&part).map_err(|error| {
            let reason = format!("the airframe has no such part: what is left {error}");
            resolver.error(path.key(name).key("mass"), reason)
        })?;
    }
    Ok(())
}
