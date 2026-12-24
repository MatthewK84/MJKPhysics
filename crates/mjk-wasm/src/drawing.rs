//! An airframe's shape for JavaScript ([#36](https://github.com/MatthewK84/MJKPhysics/issues/36)).
//!
//! [`mjk_sim::drawing`] says what each number means. Lengths are in meters and angles in
//! radians; positions and directions are in body axes, from the center of mass. A box is six
//! numbers: its center, then its size.

use mjk_sim::config::{Cuboid, load_airframe, load_scenario};
use mjk_sim::drawing::{Drawing, DrawnPropeller, DrawnRotor};
use wasm_bindgen::prelude::wasm_bindgen;

use crate::failure::Failure;
use crate::sim::SCENARIO_NAME;

/// An airframe's shape.
#[wasm_bindgen]
pub struct AirframeDrawing(Drawing);

/// A propeller, and the rotors that carry one.
#[wasm_bindgen]
pub struct PropellerDrawing(DrawnPropeller);

/// A rotor's place and direction.
#[wasm_bindgen]
pub struct RotorDrawing(DrawnRotor);

/// The shape of the airframe a scenario names, from the text of both files.
///
/// # Errors
///
/// Throws a `ConfigError` if either text is malformed.
#[wasm_bindgen]
pub fn airframe_drawing(
    scenario_toml: &str,
    airframe_toml: &str,
) -> Result<AirframeDrawing, Failure> {
    let scenario = load_scenario(SCENARIO_NAME, scenario_toml)?;
    let loaded = load_airframe(&scenario.airframe, airframe_toml)?;
    Ok(AirframeDrawing(Drawing::new(&loaded.airframe)))
}

/// A box's center, then its size.
fn numbers(cuboid: &Cuboid) -> Vec<f64> {
    [cuboid.center_m.to_array(), cuboid.size_m].concat()
}

#[wasm_bindgen]
impl AirframeDrawing {
    /// What the body and arms are made of, as `[visual]` names it.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn frame_material(&self) -> String {
        self.0.frame_material.name().to_owned()
    }

    /// The body's color, `#rrggbb`, if the file gives one.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn color(&self) -> Option<String> {
        self.0.color.clone()
    }

    /// The central body, a box.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn body(&self) -> Vec<f64> {
        numbers(&self.0.body)
    }

    /// Width of the arms.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn arm_width(&self) -> f64 {
        self.0.arm_width_m
    }

    /// Diameter of each motor.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn motor_diameter(&self) -> f64 {
        self.0.motor_diameter_m
    }

    /// Height of each motor.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn motor_height(&self) -> f64 {
        self.0.motor_height_m
    }

    /// The battery, a box, if the file says where it is.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn battery(&self) -> Option<Vec<f64>> {
        self.0.battery.as_ref().map(numbers)
    }

    /// What the vehicle stands on, as `[visual]` names it, if the file says.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn landing_gear(&self) -> Option<String> {
        self.0.landing_gear.map(|(gear, _)| gear.name().to_owned())
    }

    /// From the underside of the body to the ground, if the vehicle stands on anything.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn landing_gear_height(&self) -> Option<f64> {
        self.0.landing_gear.map(|(_, height_m)| height_m)
    }

    /// The file name of a glTF model to draw instead of the body, arms, motors, battery and landing
    /// gear, if the file gives one.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn model(&self) -> Option<String> {
        self.0.model.clone()
    }

    /// The airframe's reference point, where a model's origin goes.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn reference(&self) -> Vec<f64> {
        self.0.reference_m.to_array().to_vec()
    }

    /// The mass in kilograms, for the scale of the forces drawn on the airframe.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn mass(&self) -> f64 {
        self.0.mass_kg
    }

    /// Where the airframe's drag acts, if the file gives it any.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn center_of_pressure(&self) -> Option<Vec<f64>> {
        let center = self.0.center_of_pressure_m;
        center.map(|place| place.to_array().to_vec())
    }

    /// The propellers that rotors carry.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn propellers(&self) -> Vec<PropellerDrawing> {
        self.0
            .propellers
            .iter()
            .cloned()
            .map(PropellerDrawing)
            .collect()
    }
}

#[wasm_bindgen]
impl PropellerDrawing {
    /// Tip radius.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.0.radius_m
    }

    /// Number of blades.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn blades(&self) -> u32 {
        self.0.blades
    }

    /// The blade's stations, root to tip. Three numbers each: radius and chord over the tip
    /// radius, and twist.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn stations(&self) -> Vec<f64> {
        self.0
            .stations
            .iter()
            .flat_map(|station| [station.radius_ratio, station.chord_ratio, station.twist_rad])
            .collect()
    }

    /// The outline of the blade's section, in chords: two numbers a point, aft and up.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn section(&self) -> Vec<f64> {
        self.0.section.concat()
    }

    /// The rotors that carry it.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn rotors(&self) -> Vec<RotorDrawing> {
        self.0.rotors.iter().copied().map(RotorDrawing).collect()
    }
}

#[wasm_bindgen]
impl RotorDrawing {
    /// Its place in the airframe file, from 0, which is also its place in the state.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn index(&self) -> usize {
        self.0.index
    }

    /// The hub, where its thrust acts.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn hub(&self) -> Vec<f64> {
        self.0.hub_m.to_array().to_vec()
    }

    /// The direction of its thrust, of length 1.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn axis(&self) -> Vec<f64> {
        self.0.axis.to_array().to_vec()
    }

    /// Which way it turns, seen from the side its thrust points to: `cw` or `ccw`.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn spin(&self) -> String {
        self.0.spin.name().to_owned()
    }
}
