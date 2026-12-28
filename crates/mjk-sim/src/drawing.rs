//! An airframe's shape, for whoever draws it
//! ([#36](https://github.com/MatthewK84/MJKPhysics/issues/36)).
//!
//! What is drawn is what is flown: rotors, axes, spins, diameters and blades come from the same
//! fields as the vehicle's loads ([`crate::vehicle`]), and every position is from the center of
//! mass, in body axes, as there. The airframe's `[visual]` table adds the parts no model needs. The
//! book's *Airframe shapes* page lists what stands in for a field that is left out.

mod scene;
mod wings;

use mjk_aero::rotor::Station;
use mjk_math::{Body, Vec3};

use crate::airfoils;
use crate::config::{
    Airframe, CrossSection, Cuboid, FrameMaterial, Fuselage, LandingGear, Propeller, Spin,
};

pub use scene::{DrawnGust, DrawnSolid, SceneDrawing, SolidKind, TerrainDrawing, WindDrawing};
pub use wings::{DrawnSurface, DrawnWing, Flap, MainWing, Section, Strip};

/// The body's size over the distance from its center to the farthest hub, if `[visual]` has none.
const BODY_RATIO: [f64; 3] = [0.5, 0.5, 0.12];
/// The arms' width over the same distance, if `[visual]` has none.
const ARM_RATIO: f64 = 0.07;
/// The motors' diameter and height over the first propeller's diameter, if `[visual]` has none.
const MOTOR_RATIO: f64 = 0.11;
/// The pitch over the diameter of a blade whose file has neither stations nor a pitch.
const PITCH_RATIO: f64 = 0.5;

/// Radius and chord over the tip radius of the blade drawn where the file has no stations. It
/// resembles a small molded propeller and is no particular one.
const GENERIC_BLADE: [[f64; 2]; 7] = [
    [0.15, 0.13],
    [0.3, 0.19],
    [0.45, 0.22],
    [0.6, 0.21],
    [0.75, 0.18],
    [0.9, 0.13],
    [1.0, 0.05],
];

/// A rotor's place and direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DrawnRotor {
    /// Its place in the airframe file, from 0, which is also its place in a snapshot.
    pub index: usize,
    /// The hub from the center of mass, m: where its thrust acts.
    pub hub_m: Vec3<Body>,
    /// The unit direction of thrust.
    pub axis: Vec3<Body>,
    /// Which way it turns.
    pub spin: Spin,
}

/// A propeller, and the rotors that carry one.
#[derive(Clone, Debug, PartialEq)]
pub struct DrawnPropeller {
    /// Tip radius, m.
    pub radius_m: f64,
    /// Number of blades.
    pub blades: u32,
    /// The blade's stations, root to tip.
    pub stations: Vec<Station>,
    /// The outline of its section, in chords, as [`airfoils::outline`].
    pub section: &'static [[f64; 2]],
    /// The rotors that carry it.
    pub rotors: Vec<DrawnRotor>,
}

/// An airframe's shape, in SI units, from its center of mass.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawing {
    /// What the body and arms are made of.
    pub frame_material: FrameMaterial,
    /// Color of the body, `#rrggbb`, if the file gives one.
    pub color: Option<String>,
    /// The central body of a vehicle without wings.
    pub body: Cuboid,
    /// Width of the arms, m.
    pub arm_width_m: f64,
    /// Diameter of each motor, m.
    pub motor_diameter_m: f64,
    /// Height of each motor, m.
    pub motor_height_m: f64,
    /// The battery, if the file says where it is.
    pub battery: Option<Cuboid>,
    /// What the vehicle stands on and how far below the body the ground is, m, if the file says.
    pub landing_gear: Option<(LandingGear, f64)>,
    /// The file name of a glTF model to draw instead of all of the above, if the file gives one.
    pub model: Option<String>,
    /// The airframe's reference point, where a model's origin goes, from the center of mass, m.
    pub reference_m: Vec3<Body>,
    /// The mass, kg, for the scale of the forces drawn on it.
    pub mass_kg: f64,
    /// Where the airframe's drag acts, from the center of mass, m, if the file gives it any.
    pub center_of_pressure_m: Option<Vec3<Body>>,
    /// Every propeller that a rotor carries, by its key's order.
    pub propellers: Vec<DrawnPropeller>,
    /// Wings, tails and fins, by key; the right half of a mirrored one, then the left.
    pub wings: Vec<DrawnWing>,
    /// Every control surface, in the file's order.
    pub surfaces: Vec<DrawnSurface>,
    /// Each fuselage's cross-sections from the center of mass, nose to tail, by key; the right one
    /// of a mirrored pair, then the left.
    pub fuselages: Vec<Vec<CrossSection>>,
}

impl Drawing {
    /// The shape of `airframe`.
    #[must_use]
    pub fn new(airframe: &Airframe) -> Self {
        let cg_m = airframe.mass.cg_m();
        let visual = airframe.visual.clone().unwrap_or_default();
        let center_m = visual.body_position_m.unwrap_or_else(Vec3::zero) - cg_m;
        let propellers = propellers(airframe, cg_m);
        let (wings, surfaces) = wings::wings(airframe);
        let bodies = visual.fuselages.values();
        let fuselages = bodies.flat_map(|own| placed(own, cg_m)).collect();
        let reach_m = reach(&propellers, center_m);
        let diameter_m = propellers.first().map_or(0.0, |first| 2.0 * first.radius_m);
        let motor_m = MOTOR_RATIO * diameter_m;
        Self {
            frame_material: visual.frame_material.unwrap_or_default(),
            body: Cuboid {
                center_m,
                size_m: visual
                    .body_size_m
                    .unwrap_or_else(|| BODY_RATIO.map(|ratio| ratio * reach_m)),
            },
            arm_width_m: visual.arm_width_m.unwrap_or(ARM_RATIO * reach_m),
            motor_diameter_m: visual.motor_diameter_m.unwrap_or(motor_m),
            motor_height_m: visual.motor_height_m.unwrap_or(motor_m),
            battery: visual.battery.map(|battery| Cuboid {
                center_m: battery.center_m - cg_m,
                ..battery
            }),
            landing_gear: visual.landing_gear,
            color: visual.color,
            model: visual.model,
            reference_m: Vec3::zero() - cg_m,
            mass_kg: airframe.mass.mass_kg(),
            center_of_pressure_m: airframe
                .drag
                .as_ref()
                .map(|drag| drag.center_of_pressure_m.unwrap_or(cg_m) - cg_m),
            propellers,
            wings,
            surfaces,
            fuselages,
        }
    }

    /// Every rotor, propeller by propeller.
    pub fn rotors(&self) -> impl Iterator<Item = &DrawnRotor> {
        self.propellers
            .iter()
            .flat_map(|propeller| &propeller.rotors)
    }
}

/// The cross-sections of `fuselage` from the center of mass, and those of its mirror image.
fn placed(fuselage: &Fuselage, cg_m: Vec3<Body>) -> Vec<Vec<CrossSection>> {
    let sides: &[f64] = if fuselage.mirrored {
        &[1.0, -1.0]
    } else {
        &[1.0]
    };
    let own = |side: f64| {
        let sections = fuselage.sections.iter().map(|section| {
            let Vec3 { x, y, z, .. } = section.center_m;
            CrossSection {
                center_m: Vec3::new(x, side * y, z) - cg_m,
                ..*section
            }
        });
        sections.collect()
    };
    sides.iter().map(|side| own(*side)).collect()
}

/// From the body's center to the farthest hub, m.
fn reach(propellers: &[DrawnPropeller], center_m: Vec3<Body>) -> f64 {
    propellers
        .iter()
        .flat_map(|propeller| &propeller.rotors)
        .map(|rotor| (rotor.hub_m - center_m).norm())
        .fold(0.0, f64::max)
}

fn propellers(airframe: &Airframe, cg_m: Vec3<Body>) -> Vec<DrawnPropeller> {
    airframe
        .propellers
        .iter()
        .map(|(key, propeller)| drawn(propeller, rotors(airframe, key, cg_m)))
        .filter(|propeller| !propeller.rotors.is_empty())
        .collect()
}

/// The rotors that carry the propeller called `key`.
fn rotors(airframe: &Airframe, key: &str, cg_m: Vec3<Body>) -> Vec<DrawnRotor> {
    airframe
        .rotors
        .iter()
        .enumerate()
        .filter(|(_, rotor)| rotor.propeller == key)
        .map(|(index, rotor)| DrawnRotor {
            index,
            hub_m: rotor.position_m - cg_m,
            axis: rotor.axis,
            spin: rotor.spin,
        })
        .collect()
}

fn drawn(propeller: &Propeller, rotors: Vec<DrawnRotor>) -> DrawnPropeller {
    let blade = propeller.model.blade.as_ref();
    DrawnPropeller {
        radius_m: 0.5 * propeller.diameter_m,
        blades: propeller.blades,
        stations: blade.map_or_else(
            || generic_stations(propeller),
            |blade| blade.stations.clone(),
        ),
        section: blade
            .and_then(|blade| airfoils::outline(&blade.airfoil))
            .unwrap_or(&airfoils::e63::OUTLINE),
        rotors,
    }
}

/// [`GENERIC_BLADE`] with the twist of a screw of the propeller's pitch.
fn generic_stations(propeller: &Propeller) -> Vec<Station> {
    let pitch_m = propeller
        .pitch_m
        .unwrap_or(PITCH_RATIO * propeller.diameter_m);
    GENERIC_BLADE
        .iter()
        .map(|&[radius_ratio, chord_ratio]| {
            let around_m = core::f64::consts::PI * propeller.diameter_m * radius_ratio;
            Station {
                radius_ratio,
                chord_ratio,
                twist_rad: libm::atan(pitch_m / around_m),
            }
        })
        .collect()
}
