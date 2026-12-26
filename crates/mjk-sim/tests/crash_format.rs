//! What can break and what stands in the way, as files say it
//! ([#60](https://github.com/MatthewK84/MJKPhysics/issues/60)): the `[crash]` table of an airframe, and
//! the obstacles and the uneven ground of a scenario or a route, with what each refuses.

use mjk_contact::{Placed, Shape, distance};
use mjk_core::EngineError;
use mjk_math::{Part, Rotation, Vec3, World};
use mjk_sim::config::{
    Airframe, MAX_OBSTACLES, Obstacle, ObstacleKind, Scenario, load_airframe, load_route,
    load_scenario,
};

type Failure = Box<dyn std::error::Error>;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");

fn airframe(text: &str) -> Result<Airframe, EngineError> {
    load_airframe("airframe.toml", text).map(|loaded| loaded.airframe)
}

/// The X500's file with `new` for its only `old`.
fn changed(old: &str, new: &str) -> String {
    assert_eq!(X500.matches(old).count(), 1, "{old}");
    X500.replace(old, new)
}

/// Where and why `outcome` was refused.
fn refusal<T>(outcome: Result<T, EngineError>) -> (String, String) {
    match outcome {
        Err(EngineError::Config { path, reason, .. }) => (path.to_string(), reason),
        Err(other) => (String::new(), other.to_string()),
        Ok(_) => (String::new(), String::new()),
    }
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 * b.abs().max(1.0)
}

#[test]
fn a_crash_table_loads_in_si() {
    let crash = airframe(X500).expect("loads").crash.expect("a table");
    let own = crash.propellers.expect("propellers");
    assert!(near(own.mass_kg, 0.016_076_9) && near(own.half_m, 0.005));
    assert!(near(own.spring.stiffness_n_m, 2000.0) && near(own.spring.damping_n_s_m, 5.0));
    assert!(near(own.breaks_j, 5.0));
    let battery = crash.battery.expect("a battery");
    assert!(near(battery.holds_n_s, 2.0) && near(battery.props.mass_kg(), 0.48));
    assert!((battery.props.cg_m() - Vec3::new(0.0, 0.0, 0.044)).norm() < 1e-15);
    // A box: m/12 times the squares of the edges across each axis.
    let edges = [0.145_f64, 0.045, 0.035].map(|side| 0.04 * side * side);
    let [x, y, z] = edges;
    let inertia = battery.props.inertia_kg_m2().rows();
    let diagonal = [inertia[0][0], inertia[1][1], inertia[2][2]];
    for (found, wanted) in diagonal.into_iter().zip([y + z, x + z, x + y]) {
        assert!((found - wanted).abs() < 1e-15, "{found} {wanted}");
    }
    assert_eq!(
        battery.shape,
        Shape::cuboid([0.0725, 0.0225, 0.0175]).expect("a box")
    );
}

/// The disk of a propeller lies across its axis at its hub, as wide and as thick as it says; its mass is a
/// rod's, averaged over a turn, Eq. (CRA-7).
#[test]
fn a_propellers_disk_lies_across_its_axis() {
    let crash = airframe(X500).expect("loads").crash.expect("a table");
    let own = crash.propellers.expect("propellers");
    let hub = Vec3::new(1.0, 2.0, 3.0);
    let slanted = Vec3::new(0.6, 0.0, -0.8);
    let across = [Vec3::new(0.8, 0.0, 0.6), Vec3::new(0.0, 1.0, 0.0)];
    for axis in [slanted, Vec3::new(0.0, 0.0, -1.0), Vec3::new(0.0, 0.0, 1.0)] {
        let disk = own.disk((hub, axis), 0.2).expect("a disk");
        assert_eq!(disk.position_m, hub);
        let thick = disk.q_bp.inverse().rotate(axis);
        assert!((thick.z.abs() - 1.0).abs() < 1e-15, "{axis:?}: {thick:?}");
        let Shape::Hull(prism) = &disk.shape else {
            panic!("a prism: {:?}", disk.shape);
        };
        let up = prism.support_m(Vec3::new(0.0, 0.0, 1.0));
        assert!(near(up.z, 0.005));
        let out = prism.support_m(Vec3::new(1.0, 0.0, 0.0));
        assert!(near(out.x, 0.2) && out.y.abs() < 1e-15);
    }
    let props = own.props((hub, slanted), 0.2).expect("a body");
    let along = own.mass_kg * 0.2 * 0.2 / 3.0;
    let about = |axis: Vec3<_>| axis.dot(props.inertia_kg_m2() * axis);
    assert!((about(slanted) - along).abs() < 1e-17);
    assert!(
        across
            .into_iter()
            .all(|axis| (about(axis) - 0.5 * along).abs() < 1e-17)
    );
    assert_eq!(props.cg_m(), hub);
    assert_eq!(own.props((hub, slanted), 0.0), None);
}

#[test]
fn bad_crash_tables_are_refused() {
    let cases = [
        (
            "value = 16.0769, unit = \"g\", source = \"gazebo-x500\" }\nthickness",
            "propellers.mass.value",
        ),
        (
            "value = 10, unit = \"mm\", source = \"estimates\" }\nstiffness",
            "propellers.thickness.value",
        ),
        (
            "value = 2, unit = \"N/mm\", source = \"estimates\" }\ndamping",
            "propellers.stiffness.value",
        ),
        (
            "value = 5, unit = \"N s/m\", source = \"estimates\" }\nbreaks",
            "propellers.damping.value",
        ),
        ("value = 5, unit = \"J\"", "propellers.breaks_at.value"),
        (
            "value = 480, unit = \"g\", source = \"estimates\" }\nposition = { value = [0, 0, 44]",
            "battery.mass.value",
        ),
        ("value = 2, unit = \"N s\"", "battery.holds.value"),
    ];
    for (old, field) in cases {
        let (_, rest) = old.split_once(',').expect("a unit");
        let (path, reason) = refusal(airframe(&changed(old, &format!("value = 0,{rest}"))));
        assert_eq!(path, format!("crash.{field}"));
        assert_eq!(reason, "must be positive");
    }
    let flat = changed(
        "value = [145, 45, 35], unit = \"mm\", source = \"estimates\" }\nholds",
        "value = [145, 0, 35], unit = \"mm\", source = \"estimates\" }\nholds",
    );
    assert_eq!(refusal(airframe(&flat)).0, "crash.battery.size");
}

/// What comes off has to be part of what the aircraft is made of.
#[test]
fn a_part_that_is_not_there_is_refused() {
    let own = |old: &str, [few, many]: [&str; 2]| {
        refusal(airframe(&changed(old, &old.replace(few, many))))
    };
    let pack =
        "value = 480, unit = \"g\", source = \"estimates\" }\nposition = { value = [0, 0, 44]";
    let blades = "value = 16.0769, unit = \"g\", source = \"gazebo-x500\" }\nthickness";
    let bare = format!(
        "{X8}\n[crash.battery]\nmass = {{ value = 100, unit = \"g\" }}\n\
         position = {{ value = [0, 0, 0], unit = \"mm\" }}\n\
         size = {{ value = [90, 40, 30], unit = \"mm\" }}\n\
         holds = {{ value = 2, unit = \"N s\" }}\n"
    );
    let cases = [
        (own(pack, ["480", "4800"]), "battery.mass", "no such part"),
        (
            own(blades, ["16", "600"]),
            "propellers.mass",
            "no such part",
        ),
        (refusal(airframe(&bare)), "battery", "no [battery] to lose"),
    ];
    for ((path, reason), field, part) in cases {
        assert_eq!(path, format!("crash.{field}"));
        assert!(reason.contains(part), "{reason}");
    }
}

const START: &str = "\
schema_version = 1
kind = \"scenario\"
name = \"hold\"
airframe = \"quad.toml\"
duration_s = 2.0
start_m = [0.0, 0.0, -3.0]
cruise_m_s = 2.0
[[mission]]
hold = { duration_s = 1.0 }
";

fn scenario(rest: &str) -> Result<Scenario, EngineError> {
    load_scenario("hold.toml", &format!("{START}{rest}"))
}

fn one(kind: &str) -> Result<Obstacle, Failure> {
    let loaded = scenario(&format!("[[obstacles]]\n{kind}\n"))?;
    Ok(loaded.obstacles.into_iter().next().ok_or("an obstacle")?)
}

/// How far the point at `at_m` is from `obstacle`, m.
fn gap_m(obstacle: &Obstacle, at_m: [f64; 3]) -> Result<f64, Failure> {
    let dot = Shape::sphere(1e-3)?;
    let point = Placed {
        shape: &dot,
        position_m: Vec3::<World>::from_array(at_m),
        q_wp: Rotation::<World, Part>::identity(),
    };
    let gaps = obstacle.parts.iter().map(|part| {
        let own = Placed {
            shape: &part.shape,
            position_m: part.position_m,
            q_wp: part.q_wp,
        };
        distance(&own, &point).distance_m + 1e-3
    });
    Ok(gaps.fold(f64::INFINITY, f64::min))
}

const HOUSE: &str = "name = \"house\", foot_m = [20.0, 1.0, 0.5], size_m = [4.0, 8.0, 3.0]";

/// Each kind of obstacle stands on its foot, as large as it says and turned as it says.
#[test]
fn obstacles_stand_where_they_are_put() -> Result<(), Failure> {
    let house = format!("building = {{ {HOUSE} }}");
    let turned = format!("building = {{ {HOUSE}, yaw_deg = 90.0 }}");
    let pole = "pole = { name = \"p\", foot_m = [5.0, 0.0, 0.0], height_m = 6.0, radius_m = 0.1 }";
    let tree = "tree = { name = \"t\", foot_m = [9.0, 0.0, 0.0], height_m = 8.0, \
                trunk_radius_m = 0.2, crown_radius_m = 2.0 }";
    let net = "net = { name = \"n\", foot_m = [7.0, 0.0, -1.0], width_m = 6.0, height_m = 2.0, \
               yaw_deg = 90.0 }";
    let cases = [
        (house.as_str(), [15.0, 1.0, -1.0], 3.0),
        (&house, [20.0, 7.0, -1.0], 2.0),
        (&house, [20.0, 1.0, -4.5], 2.0),
        (&turned, [15.0, 1.0, -1.0], 1.0),
        (&turned, [20.0, 7.0, -1.0], 4.0),
        (pole, [5.0, 1.1, -3.0], 1.0),
        (pole, [5.0, 0.0, -7.0], 1.0),
        (tree, [9.0, 1.2, -1.0], 1.0),
        (tree, [9.0, 3.0, -6.0], 1.0),
        (tree, [9.0, 0.0, -9.0], 1.0),
        (net, [7.0, 1.02, -2.0], 1.0),
        (net, [11.0, 0.0, -2.0], 1.0),
        (net, [7.0, 0.0, -4.0], 1.0),
        (net, [7.0, 0.0, 0.0], 1.0),
    ];
    for (kind, at_m, wanted) in cases {
        let found = gap_m(&one(kind)?, at_m)?;
        assert!(
            (found - wanted).abs() < 1e-6,
            "{kind} {at_m:?}: {found} {wanted}"
        );
    }
    Ok(())
}

/// Each kind has its name and what it is made of.
#[test]
fn obstacles_are_made_of_something() -> Result<(), Failure> {
    let house = one(&format!("building = {{ {HOUSE} }}"))?;
    assert_eq!(
        (house.kind, house.name.as_str()),
        (ObstacleKind::Building, "house")
    );
    let kinds = [
        (ObstacleKind::Building, "building", 0.6, 0.2),
        (ObstacleKind::Pole, "pole", 0.4, 0.2),
        (ObstacleKind::Tree, "tree", 0.6, 0.05),
        (ObstacleKind::Net, "net", 1.0, 0.0),
    ];
    for (kind, name, friction, restitution) in kinds {
        assert_eq!(kind.name(), name);
        let made = kind.material();
        assert!(near(made.friction, friction) && near(made.restitution, restitution));
        assert_eq!(made.spring, None);
    }
    Ok(())
}

#[test]
fn bad_obstacles_are_refused() {
    let own = |text: &str| refusal(scenario(&format!("[[obstacles]]\n{text}\n")));
    let pole = |name: &str, foot: &str, height: &str| {
        own(&format!(
            "pole = {{ name = \"{name}\", foot_m = {foot}, height_m = {height}, radius_m = 0.1 }}"
        ))
    };
    assert_eq!(
        pole(" ", "[5.0, 0.0, 0.0]", "6.0").0,
        "obstacles[0].pole.name"
    );
    assert_eq!(
        pole("p", "[nan, 0.0, 0.0]", "6.0").0,
        "obstacles[0].pole.foot_m"
    );
    assert_eq!(pole("p", "[5.0, 0.0, 0.0]", "0.1").0, "obstacles[0].pole");
    let net = "net = { name = \"n\", foot_m = [7.0, 0.0, 0.0], width_m = 6.0, height_m = 2.0, yaw_deg = inf }";
    assert_eq!(own(net).0, "obstacles[0].net.yaw_deg");
    // The flight starts 3 m up: beside a pole there, or in it.
    let (path, reason) = pole("mast", "[0.105, 0.0, 0.0]", "6.0");
    assert_eq!(path, "obstacles[0]");
    assert_eq!(reason, "the flight would start inside `mast`");
    assert_eq!(pole("mast", "[0.115, 0.0, 0.0]", "6.0").0, "");
}

#[test]
fn too_many_obstacles_are_refused() {
    let many = |count: usize| refusal(scenario(&POST.repeat(count)));
    assert_eq!(many(MAX_OBSTACLES).0, "");
    let (path, reason) = many(MAX_OBSTACLES + 1);
    assert_eq!(path, "obstacles");
    assert_eq!(reason, "holds no more than 64; found 65");
}

const POST: &str = "\
[[obstacles]]
pole = { name = \"p\", foot_m = [5.0, 0.0, 0.0], height_m = 6.0, radius_m = 0.1 }
";

/// Things break among obstacles unless a scenario says otherwise, and nowhere else unless it does.
#[test]
fn obstacles_make_a_scenario_breakable() -> Result<(), Failure> {
    let with = |top: &str, rest: &str| {
        load_scenario("hold.toml", &format!("{top}{START}{rest}")).map(|own| own.breakable)
    };
    assert!(with("", POST)?);
    assert!(!with("", "")?);
    assert!(!with("breakable = false\n", POST)?);
    assert!(with("breakable = true\n", "")?);
    assert!(scenario(POST)?.touches_something());
    assert!(!scenario("")?.touches_something());
    Ok(())
}

const HILL: &str = "\
[ground]
friction = 0.6
[ground.terrain]
southwest_m = [-10.0, -5.0]
spacing_m = 5.0
heights_m = [[0.0, 0.0, 0.0], [1.0, 1.0, 1.0], [2.0, 2.0, 2.5], [3.0, 3.0, 3.0]]
";

#[test]
fn uneven_ground_loads_and_has_heights() -> Result<(), Failure> {
    let ground = scenario(HILL)?.ground.ok_or("ground")?;
    let height = |north: f64, east: f64| ground.height_m(Vec3::new(north, east, 0.0));
    assert!(near(height(-7.5, 0.0), 0.5) && near(height(0.0, 5.0), 2.5));
    assert!(near(height(5.0, -5.0), 3.0));
    assert!(height(5.1, 0.0) < -1e300 && height(0.0, 5.1) < -1e300);
    Ok(())
}

#[test]
fn bad_uneven_ground_is_refused() {
    let own = |old: &str, new: &str| {
        assert_eq!(HILL.matches(old).count(), 1, "{old}");
        refusal(scenario(&HILL.replace(old, new)))
    };
    assert_eq!(
        own("[1.0, 1.0, 1.0]", "[1.0, 1.0]").0,
        "ground.terrain.heights_m[1]"
    );
    assert_eq!(
        own("spacing_m = 5.0", "spacing_m = 0.0").0,
        "ground.terrain.spacing_m"
    );
    assert_eq!(
        own("[1.0, 1.0, 1.0]", "[1.0, nan, 1.0]").0,
        "ground.terrain.heights_m"
    );
    assert_eq!(
        own("friction = 0.6", "friction = 0.6\nslope_deg = 5.0").0,
        "ground.slope_deg"
    );
    assert_eq!(
        own("friction = 0.6", "friction = 0.6\nstanding = true").0,
        "ground.standing"
    );
    // The flight starts 3 m up in the middle: over ground 2 m high, 3 m high and over none.
    assert_eq!(own("2.0, 2.0, 2.5", "2.0, 2.0, 2.5").0, "");
    let (path, reason) = own("2.0, 2.0, 2.5", "2.0, 3.0, 2.5");
    assert_eq!(path, "start_m");
    assert!(reason.contains("whose height here is 3.000 m"), "{reason}");
    assert_eq!(own("[-10.0, -5.0]", "[1.0, -5.0]").0, "start_m");
}

/// A fixed-wing route has the same obstacles and ground.
#[test]
fn a_route_can_have_obstacles_and_hills() -> Result<(), Failure> {
    let text = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
    assert!(load_route("route.toml", text)?.obstacles.is_empty());
    let post = POST.replace("[5.0, 0.0, 0.0]", "[500.0, 0.0, 0.0]");
    assert_eq!(
        load_route("route.toml", &format!("{text}\n{post}"))?
            .obstacles
            .len(),
        1
    );
    let bad = post.replace("height_m = 6.0", "height_m = -6.0");
    assert_eq!(
        refusal(load_route("route.toml", &format!("{text}\n{bad}"))).0,
        "obstacles[0].pole"
    );
    let low = HILL
        .replace("heights_m = [[0.0", "heights_m = [[9.0")
        .replace("2.0, 2.0, 2.5", "900.0, 900.0, 900.0");
    assert_eq!(
        refusal(load_route("route.toml", &format!("{text}\n{low}"))).0,
        "start_m"
    );
    Ok(())
}
