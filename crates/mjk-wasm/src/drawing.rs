//! An airframe's shape for JavaScript ([#36](https://github.com/MatthewK84/MJKPhysics/issues/36)).
//!
//! [`mjk_sim::drawing`] says what each number means. Lengths are in meters and angles in
//! radians; positions and directions are in body axes, from the center of mass. A box is six
//! numbers: its center, then its size.

use mjk_core::{EngineError, FieldPath};
use mjk_math::Vec3;
use mjk_sim::config::{CrossSection, Cuboid, Elevations, load_airframe};
use mjk_sim::drawing::{
    Drawing, DrawnPropeller, DrawnRotor, DrawnSurface, DrawnWing, SceneDrawing, Section, Strip,
    TerrainDrawing,
};
use wasm_bindgen::prelude::wasm_bindgen;

use crate::failure::Failure;
use crate::sim::{SCENARIO_NAME, source};

/// An airframe's shape.
#[wasm_bindgen]
pub struct AirframeDrawing(Drawing);

/// A propeller, and the rotors that carry one.
#[wasm_bindgen]
pub struct PropellerDrawing(DrawnPropeller);

/// A rotor's place and direction.
#[wasm_bindgen]
pub struct RotorDrawing(DrawnRotor);

/// One half of a wing, or the whole of one that is not mirrored.
#[wasm_bindgen]
pub struct WingDrawing(DrawnWing);

/// A piece of a wing, straight between two sections.
#[wasm_bindgen]
pub struct StripDrawing(Strip);

/// A control surface's hinge.
#[wasm_bindgen]
pub struct SurfaceDrawing(DrawnSurface);

/// A fuselage's cross-sections.
#[wasm_bindgen]
pub struct FuselageDrawing(Vec<CrossSection>);

/// What is around a flight.
#[wasm_bindgen]
pub struct Scenery(SceneDrawing);

/// Uneven ground.
#[wasm_bindgen]
pub struct Landscape(TerrainDrawing);

/// What errors call the terrain file, whose own name the engine never sees.
const TERRAIN_NAME: &str = "terrain";

/// The shape of the airframe a scenario names, from the text of both files.
///
/// # Errors
///
/// Throws a `ConfigError` if either text is malformed.
#[wasm_bindgen]
pub fn airframe_drawing(
    scenario_toml: &str,
    airframe_toml: &str,
    terrain: Option<Vec<u8>>,
) -> Result<AirframeDrawing, Failure> {
    let flyable = source(scenario_toml, terrain).flyable(SCENARIO_NAME)?;
    let loaded = load_airframe(flyable.airframe(), airframe_toml)?;
    Ok(AirframeDrawing(Drawing::new(&loaded.airframe)))
}

/// What is around a flight, from the text of its file and of the airframe file it names.
///
/// # Errors
///
/// As [`airframe_drawing`].
#[wasm_bindgen]
pub fn scenery(
    scenario_toml: &str,
    airframe_toml: &str,
    terrain: Option<Vec<u8>>,
) -> Result<Scenery, Failure> {
    let flyable = source(scenario_toml, terrain).flyable(SCENARIO_NAME)?;
    let loaded = load_airframe(flyable.airframe(), airframe_toml)?;
    Ok(Scenery(SceneDrawing::new(&flyable, &loaded.airframe)))
}

/// The ground in the contents of a `terrain` file, with the start on it, `north_m` and `east_m` of its
/// southwest corner: what a flight over flat ground sees in the distance.
///
/// # Errors
///
/// Throws a `ConfigError` if it is no terrain file, or the start is not on it.
#[wasm_bindgen]
pub fn landscape(terrain: &[u8], north_m: f64, east_m: f64) -> Result<Landscape, Failure> {
    let field = Elevations::read(TERRAIN_NAME, terrain)?.around([north_m, east_m]);
    let field = field.ok_or_else(|| {
        let reason = "ends before the start of the flight";
        EngineError::config(TERRAIN_NAME, FieldPath::root(), reason)
    })?;
    Ok(Landscape(TerrainDrawing::from(&field)))
}

#[wasm_bindgen]
impl Landscape {
    /// The southwest corner, north and east of the start.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn southwest(&self) -> Vec<f64> {
        self.0.southwest_m.to_vec()
    }

    /// The distance between two heights.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn spacing(&self) -> f64 {
        self.0.spacing_m
    }

    /// How many heights there are to the north and to the east.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn points(&self) -> Vec<usize> {
        self.0.points.to_vec()
    }

    /// The heights above the start, in rows from the south, each from west to east.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn heights(&self) -> Vec<f64> {
        self.0.heights_m.clone()
    }
}

#[wasm_bindgen]
impl Scenery {
    /// The ground, if it is uneven. The second call has none: its heights take 8 MB.
    pub fn take_terrain(&mut self) -> Option<Landscape> {
        self.0.terrain.take().map(Landscape)
    }

    /// What each solid is: `building`, `pole`, `trunk`, `crown` or `net`.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn kinds(&self) -> Vec<String> {
        let solids = self.0.solids.iter();
        solids.map(|solid| solid.kind.name().to_owned()).collect()
    }

    /// Each solid's center (north, east, down), its size along its own axes, and its attitude, scalar
    /// first: ten numbers.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn solids(&self) -> Vec<f64> {
        let solids = self.0.solids.iter();
        let rows = solids.flat_map(|solid| {
            let q = solid.q_wp.unit_quat().quat();
            let attitude = [q.w, q.x, q.y, q.z];
            let place = solid.center_m.to_array().into_iter().chain(solid.size_m);
            place.chain(attitude)
        });
        rows.collect()
    }

    /// The sides of the box on the rope; none for a point or without a load.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn load(&self) -> Option<Vec<f64>> {
        self.0.load_m.map(|size| size.to_vec())
    }

    /// The rope's length, if there is one.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn rope(&self) -> Option<f64> {
        self.0.rope_m
    }

    /// The steady wind 2 m above the ground, north, east and down; none without a wind.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn wind(&self) -> Option<Vec<f64>> {
        let wind = self.0.wind.as_ref()?;
        Some(wind.low_m_s.to_array().to_vec())
    }

    /// Each gust's start, its velocity at its peak (north, east, down), the air until then, and 1 if it
    /// falls again or 0 if it stays: six numbers.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn gusts(&self) -> Vec<f64> {
        let gusts = self.0.wind.iter().flat_map(|wind| &wind.gusts);
        let rows = gusts.flat_map(|gust| {
            let [north, east, down] = gust.peak_m_s.to_array();
            let falls = f64::from(gust.falls);
            [gust.start_s, north, east, down, gust.length_m, falls]
        });
        rows.collect()
    }

    /// The sides of the battery that can come off.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn battery(&self) -> Option<Vec<f64>> {
        self.0.battery_m.map(|size| size.to_vec())
    }

    /// How much the ground rises for each meter north, and for each meter east.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn rise(&self) -> Vec<f64> {
        self.0.rise.to_vec()
    }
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

    /// Wings, tails and fins.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn wings(&self) -> Vec<WingDrawing> {
        self.0.wings.iter().cloned().map(WingDrawing).collect()
    }

    /// Every control surface, in the airframe file's order.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn surfaces(&self) -> Vec<SurfaceDrawing> {
        let surfaces = self.0.surfaces.iter().cloned();
        surfaces.map(SurfaceDrawing).collect()
    }

    /// Fuselages, pods and booms.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn fuselages(&self) -> Vec<FuselageDrawing> {
        let fuselages = self.0.fuselages.iter().cloned();
        fuselages.map(FuselageDrawing).collect()
    }
}

#[wasm_bindgen]
impl WingDrawing {
    /// The outline of its section, in chords: two numbers a point, aft and up.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn section(&self) -> Vec<f64> {
        self.0.outline.concat()
    }

    /// Its strips, root to tip.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn strips(&self) -> Vec<StripDrawing> {
        self.0.strips.iter().copied().map(StripDrawing).collect()
    }
}

#[wasm_bindgen]
impl StripDrawing {
    /// The inner section, then the outer one. Nine numbers each: the leading edge, the vector from
    /// there to the trailing edge, and one as long square to it, toward the upper surface.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn ends(&self) -> Vec<f64> {
        let vectors = |end: &Section| [end.leading_edge_m, end.aft_m, end.up_m];
        let all = self.0.ends.iter().flat_map(vectors);
        all.flat_map(Vec3::to_array).collect()
    }

    /// The control surface behind the hinge, by its place in the airframe file, if there is one.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn surface(&self) -> Option<usize> {
        self.0.flap.map(|flap| flap.surface)
    }

    /// Where the hinge is, in chords from the leading edge, if there is one.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn hinge(&self) -> Option<f64> {
        self.0.flap.map(|flap| flap.hinge)
    }
}

#[wasm_bindgen]
impl SurfaceDrawing {
    /// Its place in the airframe file, from 0, which is also its place in the state.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn index(&self) -> usize {
        self.0.index
    }

    /// What the file calls it.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn name(&self) -> String {
        self.0.name.clone()
    }

    /// A point on its hinge line.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn hinge(&self) -> Vec<f64> {
        self.0.hinge_m.to_array().to_vec()
    }

    /// The direction of its hinge line, of length 1, about which a positive angle turns it by the
    /// right-hand rule.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn axis(&self) -> Vec<f64> {
        self.0.axis.to_array().to_vec()
    }

    /// Its lowest and highest angle.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn limits(&self) -> Vec<f64> {
        self.0.limits_rad.to_vec()
    }
}

#[wasm_bindgen]
impl FuselageDrawing {
    /// The elliptical cross-sections, nose to tail. Five numbers each: the center, the width and
    /// the height.
    #[wasm_bindgen(getter)]
    #[must_use]
    pub fn sections(&self) -> Vec<f64> {
        let numbers = |own: &CrossSection| {
            let [x, y, z] = own.center_m.to_array();
            [x, y, z, own.width_m, own.height_m]
        };
        self.0.iter().flat_map(numbers).collect()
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
