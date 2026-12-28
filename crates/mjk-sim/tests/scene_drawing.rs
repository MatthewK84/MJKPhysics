//! What is drawn around a flight (#83): obstacles, a load and a slope as the scenario has them, and the
//! numbers that move them.

use mjk_math::{Vec3, World};
use mjk_sim::config::{Airframe, Elevations, load_airframe, load_scenario};
use mjk_sim::drawing::{DrawnSolid, SceneDrawing, SolidKind, TerrainDrawing};
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::scenario::Session;
use mjk_sim::snapshot::fields;
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const CRASH: &str = include_str!("../../../scenarios/x500-crash.toml");
const SLOPE: &str = include_str!("../../../scenarios/x500-slope.toml");
const HILLSIDE: &str = include_str!("../../../scenarios/x500-hillside.toml");
const FOOTHILLS: &str = include_str!("../../../scenarios/fixed-wing/x8-foothills.toml");
const HILLS: &[u8] = include_bytes!("../../../terrain/boulder-foothills.terrain");
const SLUNG: &str = include_str!("../../../scenarios/x500-slung-load.toml");
const HAND_LAUNCH: &str = include_str!("../../../scenarios/fixed-wing/x8-hand-launch.toml");
const ROUTE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");

type Failure = Box<dyn std::error::Error>;

fn airframe(text: &str) -> Result<Airframe, Failure> {
    Ok(load_airframe("airframe.toml", text)?.airframe)
}

fn scene(text: &str, airframe_text: &str) -> Result<SceneDrawing, Failure> {
    let flyable = Flyable::load("scene.toml", text)?;
    Ok(SceneDrawing::new(&flyable, &airframe(airframe_text)?))
}

fn session(text: &str) -> Result<Session, Failure> {
    let scenario = load_scenario("scene.toml", text)?;
    Ok(Session::new(&scenario, &airframe(X500)?)?)
}

/// The numbers called `names`, among the state and the telemetry of `session`.
fn shown<const N: usize>(session: &Session, names: [&str; N]) -> [f64; N] {
    let state: Vec<_> = fields().zip(session.snapshot()).collect();
    let telemetry = TELEMETRY_FIELDS.into_iter().zip(session.telemetry());
    let all: Vec<_> = state.into_iter().chain(telemetry).collect();
    names.map(|name| {
        let found = all.iter().find(|(channel, _)| channel.name == name);
        found.map_or(f64::INFINITY, |(_, value)| *value)
    })
}

fn place(session: &Session, names: [&str; 3]) -> Vec3<World> {
    Vec3::from_array(shown(session, names))
}

fn is_close(found: [f64; 3], expected: [f64; 3]) -> bool {
    found
        .iter()
        .zip(expected)
        .all(|(a, b)| (a - b).abs() < 1e-9)
}

/// Kind, center and size of the solids.
fn solids(scene: &SceneDrawing) -> Vec<(SolidKind, [f64; 3], [f64; 3])> {
    let all = scene.solids.iter();
    all.map(|own: &DrawnSolid| (own.kind, own.center_m.to_array(), own.size_m))
        .collect()
}

#[test]
fn obstacles_are_drawn_as_the_scenario_has_them() -> Result<(), Failure> {
    let scene = scene(CRASH, X500)?;
    let expected = [
        (SolidKind::Pole, [10.0, 0.25, -3.0], [0.16, 0.16, 6.0]),
        (SolidKind::Trunk, [14.0, -4.0, -2.5], [0.4, 0.4, 5.0]),
        (SolidKind::Crown, [14.0, -4.0, -5.0], [4.0; 3]),
        (SolidKind::Building, [18.0, 3.0, -1.5], [4.0, 6.0, 3.0]),
    ];
    let found = solids(&scene);
    assert_eq!(found.len(), expected.len());
    for (own, wanted) in found.iter().zip(expected) {
        assert_eq!(own.0, wanted.0);
        assert!(is_close(own.1, wanted.1), "{own:?}");
        assert!(is_close(own.2, wanted.2), "{own:?}");
    }
    // The shed is turned by 20°, clockwise from above: its north side faces a little east.
    let shed = scene.solids.last().ok_or("a shed")?;
    let north: Vec3<World> = shed.q_wp.rotate(Vec3::new(1.0, 0.0, 0.0));
    let (sin, cos) = libm::sincos(20_f64.to_radians());
    assert!(is_close(north.to_array(), [cos, sin, 0.0]));
    assert_eq!((scene.load_m, scene.rope_m), (None, None));
    assert_eq!(scene.rise.map(f64::to_bits), [0; 2]);
    let battery = scene.battery_m.ok_or("a battery")?;
    assert!(battery.iter().all(|side| (0.01..0.3).contains(side)));
    Ok(())
}

#[test]
fn a_net_and_a_bare_scene_are_drawn() -> Result<(), Failure> {
    let net = "\n[[obstacles]]\nnet = { name = \"fence\", foot_m = [5.0, 0.0, 0.0], width_m = 6.0, height_m = 2.0 }\n";
    let bare = scene(ROUTE, X8)?;
    assert_eq!(bare, SceneDrawing::default());
    let fenced = scene(&format!("{ROUTE}{net}"), X8)?;
    let found = solids(&fenced);
    let (kind, center, size) = found.first().ok_or("a net")?;
    assert_eq!(*kind, SolidKind::Net);
    assert!(is_close(*center, [5.0, 0.0, -1.0]));
    assert!(is_close(*size, [0.04, 6.0, 2.0]));
    let names = [
        SolidKind::Building,
        SolidKind::Pole,
        SolidKind::Trunk,
        SolidKind::Crown,
        SolidKind::Net,
    ];
    let expected = ["building", "pole", "trunk", "crown", "net"];
    assert_eq!(names.map(SolidKind::name), expected);
    Ok(())
}

#[test]
fn a_slope_and_a_load_are_drawn() -> Result<(), Failure> {
    let [north, east] = scene(SLOPE, X500)?.rise;
    let up = libm::tan(10_f64.to_radians());
    let (sin, cos) = libm::sincos(30_f64.to_radians());
    assert!(is_close([north, east, 0.0], [up * cos, up * sin, 0.0]));
    let slung = scene(SLUNG, X500)?;
    assert!(is_close(slung.load_m.ok_or("a box")?, [0.15, 0.15, 0.1]));
    assert_eq!(slung.rope_m, Some(1.5));
    let point = SLUNG.replacen("size_m = [0.15, 0.15, 0.1]\n", "", 1);
    assert_eq!(scene(&point, X500)?.load_m, None);
    Ok(())
}

/// At the start the rope hangs straight down from the center of mass, with the box under its end.
#[test]
fn the_rope_and_the_load_are_where_they_hang() -> Result<(), Failure> {
    let mut own = session(SLUNG)?;
    let top = ["rope_top_north", "rope_top_east", "rope_top_down"];
    let end = ["rope_end_north", "rope_end_east", "rope_end_down"];
    let load = ["load_north", "load_east", "load_down"];
    assert!(is_close(shown(&own, top), [0.0, 0.0, -5.0]));
    let hung = (place(&own, end) - place(&own, top)).to_array();
    assert!((hung[2] - 1.5).abs() < 1e-3, "{hung:?}");
    let below = (place(&own, load) - place(&own, end)).to_array();
    assert!(is_close(below, [0.0, 0.0, 0.05]), "{below:?}");
    // On the way north the load trails, and the rope is still as long.
    own.step(1600)?;
    let rope = place(&own, end) - place(&own, top);
    assert!((rope.norm() - 1.5).abs() < 1e-3);
    assert!(rope.x < -0.01, "{rope:?}");
    // The rope is tied to the middle of the box's top.
    let attitude = shown(
        &own,
        [
            "load_attitude_w",
            "load_attitude_x",
            "load_attitude_y",
            "load_attitude_z",
        ],
    );
    let length = attitude.iter().map(|part| part * part).sum::<f64>();
    assert!((length - 1.0).abs() < 1e-12);
    assert!((place(&own, load) - place(&own, end)).norm() - 0.05 < 1e-9);
    let shift = shown(&own, ["mass_center_x", "mass_center_z"]);
    assert_eq!(shift.map(f64::to_bits), [0; 2]);
    assert!(
        shown(&own, ["part_north_1", "part_north_4"])
            .iter()
            .all(|own| own.is_nan())
    );
    Ok(())
}

/// The first propeller comes off at the lamp post, and the center of mass moves away from it. The battery
/// comes off on the ground.
#[test]
fn lost_parts_are_where_they_fly() -> Result<(), Failure> {
    let mut own = session(CRASH)?;
    own.step(5_300)?;
    assert!(
        shown(&own, ["part_north_0", "load_north", "rope_top_down"])
            .iter()
            .all(|value| value.is_nan())
    );
    let whole = place(&own, ["mass_center_x", "mass_center_y", "mass_center_z"]);
    assert_eq!(whole, Vec3::zero());
    own.step(100)?;
    let names = ["part_north_0", "part_east_0", "part_down_0"];
    let vehicle = place(&own, ["north", "east", "down"]);
    let away = (place(&own, names) - vehicle).norm();
    assert!((0.1..1.0).contains(&away), "{away}");
    let [others, battery] = shown(&own, ["part_north_1", "part_north_4"]);
    assert!(others.is_nan() && battery.is_nan());
    // It was at the front right, above the center of mass.
    let [x, y, z] = shown(&own, ["mass_center_x", "mass_center_y", "mass_center_z"]);
    assert!(x < -1e-4 && y < -1e-4 && z > 0.0, "{x} {y} {z}");
    own.step(6_600)?;
    let lying = shown(&own, ["part_down_4"]);
    assert!((-0.1..0.0).contains(&lying[0]), "{lying:?}");
    let attitude = shown(
        &own,
        [
            "part_attitude_w_4",
            "part_attitude_x_4",
            "part_attitude_y_4",
            "part_attitude_z_4",
        ],
    );
    assert!((attitude.iter().map(|part| part * part).sum::<f64>() - 1.0).abs() < 1e-12);
    Ok(())
}

/// A fixed-wing aircraft's flight has the same numbers, all of them for what is not there.
#[test]
fn a_route_has_no_loose_things() -> Result<(), Failure> {
    let flyable = Flyable::load("route.toml", HAND_LAUNCH)?;
    let session = AnySession::new(&flyable, &airframe(X8)?)?;
    let around: Vec<f64> = session.telemetry().into_iter().skip(43).collect();
    assert_eq!(around.len(), 51);
    let (shift, rest) = around.split_at(3);
    assert!(shift.iter().all(|value| value.to_bits() == 0));
    assert!(rest.iter().all(|value| value.is_nan()));
    Ok(())
}

/// The ground under a flight is drawn from the heights that it touches, for both kinds of flight.
#[test]
fn uneven_ground_is_drawn_as_it_is_touched() -> Result<(), Failure> {
    let hills = Elevations::read("hills", HILLS)?;
    for (text, airframe_text, origin_m) in [
        (HILLSIDE, X500, [3000.0, 4600.0]),
        (FOOTHILLS, X8, [5400.0, 4500.0]),
    ] {
        let flyable = Flyable::load_over("scene.toml", text, Some(&hills))?;
        let drawn = SceneDrawing::new(&flyable, &airframe(airframe_text)?);
        let field = hills
            .around(origin_m)
            .ok_or("the origin is on the ground")?;
        assert_eq!(drawn.terrain, Some(TerrainDrawing::from(&field)));
        assert_eq!(field.points(), [1001, 1001]);
        let start_m = field.height_m(0.0, 0.0);
        assert!(start_m.is_some_and(|height_m| height_m.abs() < 1e-9));
    }
    assert_eq!(scene(SLOPE, X500)?.terrain, None);
    Ok(())
}
