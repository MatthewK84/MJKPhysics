//! An airframe's shape (#36): rotors drawn where their thrust acts, blades as the file gives
//! them, and what stands in for a field that is left out.

use mjk_math::{Body, Vec3};
use mjk_sim::airfoils;
use mjk_sim::config::{Airframe, FrameMaterial, LandingGear, RotorChoice, load_airframe};
use mjk_sim::drawing::Drawing;
use mjk_sim::vehicle::Multirotor;

const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const E63: &str = include_str!("../src/airfoils/xfoil/e63.dat");

fn airframe(text: &str) -> Option<Airframe> {
    let loaded = load_airframe("test.toml", text).ok()?;
    Some(loaded.airframe)
}

/// `text` without its `[visual]` table, the last of the file.
fn without_looks(text: &str) -> Option<&str> {
    text.split_once("\n[visual]\n").map(|(before, _)| before)
}

/// The hubs as drawn and as flown, in the file's order.
fn hubs(airframe: &Airframe) -> Option<[Vec<Vec3<Body>>; 2]> {
    let drawing = Drawing::new(airframe);
    let mut rotors: Vec<_> = drawing.rotors().copied().collect();
    rotors.sort_by_key(|rotor| rotor.index);
    let vehicle = Multirotor::from_airframe(airframe, RotorChoice::default()).ok()?;
    let flown = vehicle.rotors().iter().map(|rotor| rotor.hub_b).collect();
    Some([rotors.iter().map(|rotor| rotor.hub_m).collect(), flown])
}

fn close(found: f64, expected: f64) -> bool {
    (found - expected).abs() < 1e-12
}

fn all_close(found: [f64; 3], expected: [f64; 3]) -> bool {
    found.iter().zip(expected).all(|(a, b)| close(*a, b))
}

#[test]
fn every_rotor_is_drawn_where_its_thrust_acts() {
    for text in [CRAZYFLIE, EXAMPLE, X500] {
        let airframe = airframe(text).expect("loads");
        let [drawn, flown] = hubs(&airframe).expect("flies");
        assert_eq!(drawn.len(), 4);
        assert_eq!(drawn, flown);
        for rotor in Drawing::new(&airframe).rotors() {
            assert_eq!(rotor.axis, airframe.rotors[rotor.index].axis);
            assert_eq!(rotor.spin, airframe.rotors[rotor.index].spin);
        }
    }
}

#[test]
fn moving_a_rotor_in_the_file_moves_the_drawn_and_the_flown_one() {
    let moved = EXAMPLE.replacen("[159.1, 159.1, -35]", "[179.1, 164.1, -45]", 1);
    assert_ne!(moved, EXAMPLE);
    let before = hubs(&airframe(EXAMPLE).expect("loads")).expect("flies");
    let after = hubs(&airframe(&moved).expect("loads")).expect("flies");
    for (old, new) in before.iter().zip(&after) {
        let by = (new[0] - old[0]).to_array();
        assert!(all_close(by, [0.02, 0.005, -0.01]));
        assert_eq!(old[1..], new[1..]);
    }
}

#[test]
fn the_looks_of_the_file_are_drawn_from_the_center_of_mass() {
    let airframe = airframe(X500).expect("loads");
    let cg_m = airframe.mass.cg_m();
    assert!(
        cg_m.to_array()[2] < -1e-3,
        "a center of mass that is not at 0"
    );
    let drawing = Drawing::new(&airframe);
    assert_eq!(drawing.frame_material, FrameMaterial::CarbonFiber);
    assert_eq!(drawing.color.as_deref(), Some("#2b2b2b"));
    assert_eq!(drawing.body.center_m, Vec3::zero() - cg_m);
    assert!(all_close(drawing.body.size_m, [0.144, 0.144, 0.032]));
    let sizes = [
        drawing.arm_width_m,
        drawing.motor_diameter_m,
        drawing.motor_height_m,
    ];
    assert!(all_close(sizes, [0.016, 0.028, 0.03]));
    let battery = drawing.battery.expect("a battery");
    assert_eq!(battery.center_m, Vec3::new(0.0, 0.0, 0.044) - cg_m);
    assert!(all_close(battery.size_m, [0.145, 0.045, 0.035]));
    assert_eq!(drawing.landing_gear, Some((LandingGear::Skids, 0.215)));
}

#[test]
fn a_file_without_looks_gets_sizes_from_its_rotors() {
    let bare = without_looks(CRAZYFLIE).expect("has looks");
    let drawing = Drawing::new(&airframe(bare).expect("loads"));
    let reach_m = 0.032_527 * core::f64::consts::SQRT_2;
    assert_eq!(drawing.frame_material, FrameMaterial::Plastic);
    assert_eq!(drawing.color, None);
    assert_eq!(drawing.body.center_m, Vec3::zero());
    let [length, width, height] = drawing.body.size_m;
    assert!(close(length, 0.5 * reach_m) && close(width, 0.5 * reach_m));
    assert!(close(height, 0.12 * reach_m));
    assert!(close(drawing.arm_width_m, 0.07 * reach_m));
    assert!(close(drawing.motor_diameter_m, 0.11 * 0.045));
    assert!(close(drawing.motor_height_m, 0.11 * 0.045));
    assert_eq!(drawing.battery, None);
    assert_eq!(drawing.landing_gear, None);
}

#[test]
fn blades_are_the_ones_that_fly() {
    let airframe = airframe(X500).expect("loads");
    let drawing = Drawing::new(&airframe);
    let [propeller] = drawing.propellers.as_slice() else {
        panic!("one kind of propeller");
    };
    let flown = airframe.propellers["t1045"].model.blade.as_ref();
    assert_eq!(propeller.stations, flown.expect("blades").stations);
    assert_eq!((propeller.radius_m, propeller.blades), (0.13, 2));
    assert_eq!(propeller.section, airfoils::e63::OUTLINE);
    let order: Vec<usize> = propeller.rotors.iter().map(|rotor| rotor.index).collect();
    assert_eq!(order, [0, 1, 2, 3]);
}

#[test]
fn blades_the_file_does_not_have_are_twisted_like_a_screw() {
    let pitched = CRAZYFLIE.replacen(
        "[propellers.45mm]\n",
        "[propellers.45mm]\npitch = { value = 30, unit = \"mm\", source = \"estimates\" }\n",
        1,
    );
    for (text, pitch_m) in [(CRAZYFLIE, 0.0225), (pitched.as_str(), 0.03)] {
        let drawing = Drawing::new(&airframe(text).expect("loads"));
        let propeller = drawing.propellers.first().expect("a propeller");
        assert_eq!(propeller.section, airfoils::e63::OUTLINE);
        assert_eq!(propeller.stations.len(), 7);
        for station in &propeller.stations {
            // A turn of the screw advances by the pitch wherever on the blade it is measured.
            let radius_m = station.radius_ratio * propeller.radius_m;
            let advance = 2.0 * core::f64::consts::PI * radius_m * libm::tan(station.twist_rad);
            assert!(close(advance, pitch_m), "{advance}");
        }
    }
}

#[test]
fn a_propeller_no_rotor_carries_is_not_drawn() {
    let spare = EXAMPLE.replacen(
        "[visual]",
        "[propellers.spare]\n\
         diameter = { value = 5, unit = \"in\", source = \"illustrative\" }\n\
         blades = { value = 3, unit = \"1\", source = \"illustrative\" }\n\
         max_thrust = { value = 5, unit = \"N\", source = \"illustrative\" }\n[visual]",
        1,
    );
    let airframe = airframe(&spare).expect("loads");
    assert_eq!(airframe.propellers.len(), 2);
    assert_eq!(Drawing::new(&airframe).propellers.len(), 1);
}

#[test]
fn the_outline_is_the_one_the_polars_were_made_from() {
    let points: Vec<Vec<f64>> = E63
        .lines()
        .skip(1)
        .map(|line| {
            line.split_whitespace()
                .filter_map(|x| x.parse().ok())
                .collect()
        })
        .collect();
    let outline = airfoils::outline("e63").expect("built in");
    assert_eq!(
        points,
        outline
            .iter()
            .map(|point| point.to_vec())
            .collect::<Vec<_>>()
    );
    assert_eq!(airfoils::outline("e64"), None);
    for name in airfoils::NAMES {
        assert!(airfoils::outline(name).is_some());
    }
}

#[test]
fn sizes_left_out_are_measured_from_the_bodys_own_center() {
    let bare = without_looks(EXAMPLE).expect("has looks");
    let lower = format!(
        "{bare}\n[visual]\n\
         body_position = {{ value = [0, 0, 10], unit = \"mm\", source = \"illustrative\" }}\n"
    );
    let airframe = airframe(&lower).expect("loads");
    let drawing = Drawing::new(&airframe);
    let center_m = Vec3::new(0.0, 0.0, 0.01) - airframe.mass.cg_m();
    assert_eq!(drawing.body.center_m, center_m);
    // The hubs are 35 mm above the reference point, so 45 mm above the body.
    let reach_m = libm::sqrt(2.0 * 0.1591 * 0.1591 + 0.045 * 0.045);
    assert!(close(drawing.arm_width_m, 0.07 * reach_m));
}

#[test]
fn materials_and_landing_gear_are_named_as_the_file_writes_them() {
    let looks = |text: &str| Some(Drawing::new(&airframe(text)?));
    for material in [
        FrameMaterial::CarbonFiber,
        FrameMaterial::Aluminum,
        FrameMaterial::CircuitBoard,
        FrameMaterial::Foam,
        FrameMaterial::Plastic,
        FrameMaterial::Composite,
    ] {
        let named = format!("frame_material = \"{}\"", material.name());
        let text = EXAMPLE.replacen("frame_material = \"plastic\"", &named, 1);
        assert_eq!(looks(&text).expect("loads").frame_material, material);
    }
    for gear in [LandingGear::Feet, LandingGear::Skids] {
        let named = format!("landing_gear = \"{}\"", gear.name());
        let text = EXAMPLE.replacen("landing_gear = \"skids\"", &named, 1);
        let drawn = looks(&text).expect("loads").landing_gear;
        assert_eq!(drawn.map(|(kind, _)| kind), Some(gear));
    }
}

#[test]
fn a_model_is_placed_at_the_reference_point() {
    let plain = airframe(X500).expect("loads");
    let modeled = X500.replacen(
        "\n[visual]\n",
        "\n[visual]\nmodel = \"x500_v2-a.1.glb\"\n",
        1,
    );
    let drawing = Drawing::new(&airframe(&modeled).expect("loads"));
    assert_eq!(drawing.model.as_deref(), Some("x500_v2-a.1.glb"));
    assert_eq!(drawing.reference_m, Vec3::zero() - plain.mass.cg_m());
    // The propellers stay the ones that fly.
    let before = Drawing::new(&plain);
    assert_eq!(before.model, None);
    assert_eq!(drawing.propellers, before.propellers);
}

#[test]
fn the_center_of_pressure_is_where_the_drag_acts() {
    let center = |text: &str| {
        let airframe = airframe(text)?;
        Some((
            Drawing::new(&airframe).center_of_pressure_m,
            airframe.mass.cg_m(),
        ))
    };
    let (found, cg_m) = center(EXAMPLE).expect("loads");
    assert_eq!(found, Some(Vec3::new(0.0, 0.0, -0.01) - cg_m));
    // Without a place of its own the drag acts at the center of mass; without drag there is no place.
    let line =
        "center_of_pressure = { value = [0, 0, -10], unit = \"mm\", source = \"illustrative\" }\n";
    let unplaced = EXAMPLE.replacen(line, "", 1);
    assert_ne!(unplaced, EXAMPLE);
    let (at_mass, _) = center(&unplaced).expect("loads");
    assert_eq!(at_mass, Some(Vec3::zero()));
    let (none, _) = center(CRAZYFLIE).expect("loads");
    assert_eq!(none, None);
}
