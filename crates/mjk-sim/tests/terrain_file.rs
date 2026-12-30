//! Terrain files ([#62](https://github.com/MatthewK84/MJKPhysics/issues/62)): what one holds, which
//! ones are refused, and flights over the ground in one, recorded and flown again.

use mjk_core::EngineError;
use mjk_math::Vec3;
use mjk_sim::config::{
    Elevations, Ground, fingerprint, load_route, load_route_over, load_scenario,
    load_scenario_over, terrain_file,
};
use mjk_sim::flyable::{Flyable, airframe_file};
use mjk_sim::run_log::{ReplayError, ScenarioSource, TerrainSource, record_scenario, replay_run};

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const RECTANGLE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
const BOULDER: &[u8] = include_bytes!("../../../terrain/boulder-foothills.terrain");

/// A vehicle 3 m above the ground that lands on it.
const LANDING: &str = "\
schema_version = 1
kind = \"scenario\"
name = \"hill\"
airframe = \"x500.toml\"
rotor_model = \"coefficients\"
duration_s = 8.0
start_m = [0.0, 0.0, -1.0]
cruise_m_s = 1.0
[ground]
friction = 0.8
[ground.terrain]
file = \"hill.terrain\"
origin_m = [15.0, 10.0]
[[mission]]
land = {}
";

type Failure = Box<dyn std::error::Error>;

/// Ground 30 m by 20 m that rises 1 m in 10 to the north from 1,600 m, with a ridge along its east.
fn hill() -> Result<Elevations, Failure> {
    let rows = [1600.0, 1601.0, 1602.0, 1603.0];
    let heights = rows
        .iter()
        .flat_map(|own| [*own, *own, own + 4.0])
        .collect();
    Ok(Elevations::new(10.0, [4, 3], heights)?)
}

fn refusal<T>(result: Result<T, EngineError>) -> (String, String) {
    match result {
        Err(EngineError::Config { path, reason, .. }) => (path.to_string(), reason),
        _ => (String::new(), String::new()),
    }
}

fn near(found: f64, wanted: f64, within: f64) -> bool {
    (found - wanted).abs() <= within
}

/// The example in the module's table, byte by byte.
#[test]
fn a_file_is_a_header_and_heights() -> Result<(), Failure> {
    let own = Elevations::new(2.0, [2, 3], vec![5.0, 5.5, 6.0, 5.25, 5.0, 5.01])?;
    let mut wanted = b"MJKTERR1\x02\x00\x00\x00\x03\x00\x00\x00".to_vec();
    for value in [2.0_f64, 5.0, 0.01] {
        wanted.extend(value.to_le_bytes());
    }
    for steps in [0_u16, 50, 100, 25, 0, 1] {
        wanted.extend(steps.to_le_bytes());
    }
    assert_eq!(own.write(), wanted);
    assert_eq!(own.points(), [2, 3]);
    assert!(near(own.spacing_m(), 2.0, 0.0));
    let [low, high] = own.range_m();
    assert!(near(low, 5.0, 0.0) && near(high, 6.0, 0.0));
    Ok(())
}

/// `takeoff` and `land` count from the ground below the vehicle, wherever it has flown to.
#[test]
fn a_mission_lands_on_the_hill() -> Result<(), Failure> {
    let uphill = "waypoint = { position_m = [10.0, 0.0, -4.0], stop = true }\n[[mission]]\n";
    let mission = format!("{uphill}takeoff = {{ altitude_m = 2.0 }}\n[[mission]]\nland = {{}}");
    let text = LANDING
        .replace("land = {}", &mission)
        .replace("duration_s = 8.0", "duration_s = 60.0");
    let scenario = load_scenario_over("hill", &text, Some(&hill()?))?;
    // The ground rises 1 m in 10 to the north.
    let trajectory = &scenario.trajectory;
    assert!(near(trajectory.end().position_m.z, -1.0, 1e-9));
    let above = trajectory.sample(trajectory.last_leg_s()).position_m;
    assert!(near(above.z, -3.0, 1e-9), "{above:?}");
    let beyond = text.replace("[10.0, 0.0, -4.0]", "[40.0, 0.0, -4.0]");
    let (path, reason) = refusal(load_scenario_over("hill", &beyond, Some(&hill()?)));
    assert_eq!(path, "mission[1]");
    assert_eq!(reason, "there is no ground below it");
    Ok(())
}

/// Heights read back are within half a step, and what is written of those is the same file.
#[test]
fn a_file_read_back_is_the_same() -> Result<(), Failure> {
    let heights: Vec<f64> = (0..2_000)
        .map(|index| 1_000.0 * libm::sin(f64::from(index) * 0.37))
        .collect();
    let own = Elevations::new(5.0, [40, 50], heights)?;
    let bytes = own.write();
    let read = Elevations::read("own.terrain", &bytes)?;
    let step_m = 2_000.0 / 65_535.0;
    let ([low, high], [read_low, read_high]) = (own.range_m(), read.range_m());
    assert!(near(low, read_low, step_m / 2.0) && near(high, read_high, step_m / 2.0));
    assert_eq!(read.points(), own.points());
    assert_eq!(read.write().len(), bytes.len());
    assert!(near(
        Elevations::read("own.terrain", &read.write())?.range_m()[1],
        read_high,
        1e-9
    ));
    Ok(())
}

#[test]
fn a_file_that_is_not_whole_is_refused() -> Result<(), Failure> {
    let bytes = hill()?.write();
    let read = |own: &[u8]| refusal(Elevations::read("hill.terrain", own)).1;
    let not_one = "is not a terrain file: `mjk terrain import` writes one";
    assert_eq!(read(b""), not_one);
    assert_eq!(
        read(b"schema_version = 1\n kind = \"airframe\"\n name = \"x500\""),
        not_one
    );
    assert_eq!(read(bytes.get(..39).ok_or("a header")?), not_one);
    let cut = bytes.get(..bytes.len() - 2).ok_or("a body")?;
    assert_eq!(read(cut), "says it has 4 by 3 heights; found 11");
    let odd = bytes.get(..bytes.len() - 1).ok_or("a body")?;
    assert_eq!(read(odd), "says it has 4 by 3 heights; found 11");
    let long: Vec<u8> = bytes.iter().copied().chain([0, 0]).collect();
    assert_eq!(read(&long), "says it has 4 by 3 heights; found 13");
    // Heights that are no numbers, and more of them than there can be.
    let mut wrong = bytes.clone();
    wrong.splice(24..32, f64::NAN.to_le_bytes());
    assert_eq!(read(&wrong), "every height must be finite");
    let mut huge = bytes.clone();
    huge.splice(8..16, [0xff; 8]);
    assert!(read(&huge).starts_with("says it has 4294967295 by 4294967295 heights"));
    Ok(())
}

/// The world's origin is on the ground at the place that a scenario names.
#[test]
fn a_scenario_puts_its_origin_on_the_terrain() -> Result<(), Failure> {
    let hill = hill()?;
    let ground: Ground = load_scenario_over("hill.toml", LANDING, Some(&hill))?
        .ground
        .ok_or("ground")?;
    let height = |north: f64, east: f64| ground.height_m(Vec3::new(north, east, 0.0));
    assert!(near(height(0.0, 0.0), 0.0, 1e-9));
    assert!(near(height(15.0, 0.0), 1.5, 1e-9) && near(height(-15.0, -10.0), -1.5, 1e-9));
    assert!(near(height(5.0, 10.0), 4.5, 1e-9));
    assert!(height(15.1, 0.0) < -1e300 && height(0.0, 10.1) < -1e300);
    let route = format!(
        "{RECTANGLE}\n[ground]\nfriction = 0.8\n[ground.terrain]\nfile = \"b\"\norigin_m = [15.0, 10.0]\n"
    );
    let over = load_route_over("route.toml", &route, Some(&hill))?;
    assert!(over.ground.is_some_and(|own| own.terrain.is_some()));
    assert_eq!(
        refusal(load_route("route.toml", &route)).0,
        "ground.terrain.file"
    );
    Ok(())
}

#[test]
fn a_terrain_that_cannot_be_used_is_refused() -> Result<(), Failure> {
    let hill = hill()?;
    let over = |text: &str| refusal(load_scenario_over("hill.toml", text, Some(&hill)));
    assert_eq!(
        refusal(load_scenario("hill.toml", LANDING)),
        (
            "ground.terrain.file".to_owned(),
            "the heights in hill.terrain were not given to the engine".to_owned()
        )
    );
    assert_eq!(
        over(&LANDING.replace("[15.0, 10.0]", "[30.1, 10.0]")),
        (
            "ground.terrain.origin_m".to_owned(),
            "must be on the terrain, which is 30 m by 20 m".to_owned()
        )
    );
    assert_eq!(over(&LANDING.replace("-1.0]", "0.1]")).0, "start_m");
    Ok(())
}

/// Heights come from a file or are written out: a mixture, or half of either, is refused by name.
#[test]
fn half_a_terrain_table_is_refused() -> Result<(), Failure> {
    let land = hill()?;
    let grid = "southwest_m = [-5.0, -5.0]\nspacing_m = 10.0\nheights_m = [[0.0, 0.0], [0.0, 0.0]]";
    let from_file = "file = \"hill.terrain\"\norigin_m = [15.0, 10.0]";
    let of = |table: &str| {
        let text = LANDING.replace(from_file, table);
        refusal(load_scenario_over("hill.toml", &text, Some(&land)))
    };
    assert_eq!(of(grid), (String::new(), String::new()));
    for (index, name) in ["southwest_m", "spacing_m", "heights_m"].iter().enumerate() {
        let rest: Vec<&str> = grid.lines().filter(|own| !own.starts_with(name)).collect();
        let (path, reason) = of(&rest.join("\n"));
        assert_eq!(path, format!("ground.terrain.{name}"));
        assert!(reason.starts_with("is missing: uneven ground needs `file`"));
        let line = grid.lines().nth(index).ok_or("a line")?;
        let twice = of(&format!("{from_file}\n{line}"));
        assert_eq!(twice.0, format!("ground.terrain.{name}"));
        assert_eq!(
            twice.1,
            "is in the terrain file, so it must not be here too"
        );
    }
    assert_eq!(of("file = \"hill.terrain\"").0, "ground.terrain.origin_m");
    let (path, reason) = of(&format!("{grid}\norigin_m = [0.0, 0.0]"));
    assert_eq!(path, "ground.terrain.origin_m");
    assert_eq!(reason, "is a place in a terrain file, so it needs `file`");
    Ok(())
}

/// A menu can name the aircraft of a scenario without reading its terrain.
#[test]
fn the_airframe_is_named_without_the_terrain() -> Result<(), Failure> {
    assert_eq!(airframe_file("hill.toml", LANDING)?, "x500.toml");
    let route = airframe_file("route.toml", RECTANGLE)?;
    assert_eq!(route, load_route("route.toml", RECTANGLE)?.airframe);
    assert!(airframe_file("hill.toml", &LANDING.replace("friction", "frictoin")).is_err());
    assert!(airframe_file("hill.toml", "kind = 3").is_err());
    Ok(())
}

/// Front ends learn from the text which file to read.
#[test]
fn a_text_says_which_terrain_it_needs() {
    assert_eq!(terrain_file(LANDING).as_deref(), Some("hill.terrain"));
    assert_eq!(terrain_file(RECTANGLE), None);
    assert_eq!(terrain_file("[ground]\nfriction = 0.5"), None);
    assert_eq!(terrain_file("[ground.terrain]\nspacing_m = 5.0"), None);
    assert_eq!(terrain_file("[ground.terrain]\nfile = 5"), None);
    assert_eq!(terrain_file("not a [document"), None);
}

/// A run over a terrain file is recorded with the file's fingerprint, and replayed over the same file
/// only.
#[test]
fn a_run_over_terrain_replays_over_the_same_terrain() -> Result<(), Failure> {
    let source = ScenarioSource {
        scenario_file: "hill.toml".to_owned(),
        scenario_text: LANDING.to_owned(),
        airframe_file: "x500.toml".to_owned(),
        airframe_text: X500.to_owned(),
        design_text: None,
        terrain: Some(TerrainSource::new(
            "hill.terrain".to_owned(),
            hill()?.write(),
        )),
    };
    assert!(matches!(source.flyable("hill.toml")?, Flyable::Scenario(_)));
    let record = record_scenario(&source, None).map_err(|error| error.to_string())?;
    assert!(!record.log.contacts.is_empty(), "it lands on the hill");
    let report = replay_run("run.json", &record.log).map_err(|error| error.to_string())?;
    assert_eq!(report.divergence, None);

    let mut changed = record.log;
    let own = changed.source.as_mut().and_then(|own| own.terrain.as_mut());
    let terrain = own.ok_or("a terrain")?;
    assert_eq!(
        terrain.hash,
        format!("{:016x}", fingerprint(&terrain.bytes))
    );
    if let Some(last) = terrain.bytes.last_mut() {
        *last ^= 1;
    }
    let Err(ReplayError::Log(error)) = replay_run("run.json", &changed) else {
        return Err("a replay over other ground".into());
    };
    let (path, reason) = refusal::<()>(Err(error));
    assert_eq!(path, "source.terrain.hash");
    assert!(reason.contains("flown over hill.terrain with"), "{reason}");
    Ok(())
}

/// The shipped piece of Colorado is 10 km by 10 km. Its highest point is South Boulder Peak, 2,606 m, of
/// which a grid of 10 m misses the last few.
#[test]
fn the_shipped_terrain_is_the_boulder_foothills() -> Result<(), Failure> {
    let own = Elevations::read("boulder-foothills.terrain", BOULDER)?;
    assert_eq!(own.points(), [1001, 1001]);
    assert!(near(own.spacing_m(), 10.0, 0.0));
    let [low, high] = own.range_m();
    assert!(
        near(low, 1_586.0, 1.0) && near(high, 2_600.0, 1.0),
        "{low} {high}"
    );
    Ok(())
}
