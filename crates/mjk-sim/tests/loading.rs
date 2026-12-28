//! Where a flight's rotors and wing carry their thrust and lift (#68), against its telemetry and
//! the coefficients.

use mjk_aero::fixed_wing::STRIPS;
use mjk_aero::rotor::{DiskLoading, LOADING_RINGS, LOADING_SECTORS};
use mjk_math::{Body, Vec3};
use mjk_sim::config::{Airframe, load_airframe};
use mjk_sim::drawing::MainWing;
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::loading::{Carriers, LOADING_LEN, Loading, LoadingLog, ROTOR_LEN, STRIP_LEN};
use mjk_sim::log::Sample;
use mjk_sim::telemetry::TELEMETRY_FIELDS;

const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const CRAZYFLIE: &str = include_str!("../../../airframes/crazyflie-2.toml");
const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8-2018.toml");
const DUST: &str = include_str!("../../../scenarios/x500-dust.toml");
const CRASH: &str = include_str!("../../../scenarios/x500-crash.toml");

/// Two seconds with a push to the north in wind, `model` naming the rotors' model.
fn pushed(model: &str) -> String {
    format!(
        "schema_version = 1\nkind = \"scenario\"\nname = \"pushed\"\nairframe = \"a.toml\"\n\
         {model}\nduration_s = 2.0\nstart_m = [0.0, 0.0, -10.0]\ncruise_m_s = 2.0\n\
         [[mission]]\nhold = {{ duration_s = 2.0 }}\n\
         [[events]]\npush = {{ time_s = 0.05, velocity_m_s = [6.0, 2.0, 1.0] }}\n"
    )
}

fn airframe(text: &str) -> Option<Airframe> {
    Some(load_airframe("a.toml", text).ok()?.airframe)
}

/// The flight of `scenario` with `aircraft` after `ticks`, and what carries it.
fn flown(scenario: &str, aircraft: &str, ticks: u32) -> Option<(AnySession, Carriers)> {
    let own = airframe(aircraft)?;
    let flyable = Flyable::load("scenario.toml", scenario).ok()?;
    let mut session = AnySession::new(&flyable, &own).ok()?;
    session.step(ticks).ok()?;
    Some((session, Carriers::of(&own)))
}

/// The number called `name` in the telemetry of `session`; infinity if there is none.
fn shown(session: &AnySession, name: &str) -> f64 {
    let row = session.telemetry();
    let mut named = TELEMETRY_FIELDS.iter().zip(row);
    let found = named.find(|(field, _)| field.name == name);
    found.map_or(f64::INFINITY, |(_, value)| value)
}

fn close(found: f64, expected: f64, tolerance: f64) -> bool {
    (found - expected).abs() <= tolerance
}

#[test]
fn every_disk_adds_up_to_the_thrust_of_the_telemetry() {
    let models = [
        "",
        "rotor_model = \"coefficients\"",
        "rotor_model = \"bemt\"",
    ];
    let flights = models
        .into_iter()
        .chain([""])
        .zip([X500, X500, X500, EXAMPLE]);
    for (model, aircraft) in flights {
        let Some((session, carriers)) = flown(&pushed(model), aircraft, 100) else {
            assert_eq!(model, "a flight");
            continue;
        };
        let loading = session.loading(&carriers);
        assert_eq!(loading.rotors.len(), 4);
        assert!(loading.wing.is_none());
        for (index, rotor) in loading.rotors.iter().enumerate() {
            let thrust = shown(&session, &format!("rotor_thrust_{index}"));
            let found = rotor.map_or(f64::NAN, |own| own.disk.thrust_n());
            assert!(thrust > 0.5, "{thrust}");
            assert!(
                close(found, thrust, 1e-9 * thrust),
                "{model}: {found} N, not {thrust}"
            );
        }
    }
}

#[test]
fn a_rotor_without_blades_is_spread_as_its_blades_would_be() {
    let hover = include_str!("../../../scenarios/x500-hover.toml");
    let crazyflie = include_str!("../../../scenarios/crazyflie-hover.toml");
    let first = |scenario: &str, aircraft: &str| {
        let (session, carriers) = flown(scenario, aircraft, 0)?;
        let loading = session.loading(&carriers);
        Some(loading.rotors.first().copied().flatten()?.disk)
    };
    let means = |disk: DiskLoading| disk.pressure_pa.map(|ring| ring.iter().sum::<f64>() / 24.0);
    // The coefficients' thrust as the blades of the same hover would carry it.
    let blades = hover.replace(
        "rotor_model = \"coefficients\"",
        "rotor_model = \"bemt-oblique\"",
    );
    let (Some(spread), Some(solved)) = (first(hover, X500), first(&blades, X500)) else {
        assert_eq!("no", "flight");
        return;
    };
    for (own, other) in means(spread).iter().zip(means(solved)) {
        assert!(close(*own, other, 0.02 * other), "{own} Pa, not {other}");
    }
    // This one's file has no blades.
    let even = first(crazyflie, CRAZYFLIE).map(means);
    let ends = even.map(|rings| (rings.first().copied(), rings.last().copied()));
    assert!(ends.is_some_and(|(inner, outer)| inner.is_some() && inner == outer));
}

#[test]
fn near_the_ground_and_after_a_crash_too() {
    for (scenario, ticks) in [(DUST, 5_000), (CRASH, 6_000)] {
        let Some((session, carriers)) = flown(scenario, X500, ticks) else {
            assert_eq!(scenario, "a flight");
            continue;
        };
        for (index, rotor) in session.loading(&carriers).rotors.iter().enumerate() {
            let thrust = shown(&session, &format!("rotor_thrust_{index}"));
            let found = rotor.map_or(f64::NAN, |own| own.disk.thrust_n());
            assert!(close(found, thrust, 1e-9), "{found} N, not {thrust}");
        }
    }
}

#[test]
fn a_disk_lies_across_its_axis_with_its_sectors_behind_the_motion() {
    let Some((session, carriers)) = flown(&pushed(""), X500, 51) else {
        assert_eq!("no", "flight");
        return;
    };
    // Just after the push it moves north and a little east, nearly level and facing north.
    let motion = Vec3::<Body>::new(6.0, 2.0, 0.0) / 40.0_f64.sqrt();
    let rotors = session.loading(&carriers).rotors;
    let mut turns = Vec::new();
    for own in rotors.iter().flatten() {
        assert!(own.trailing_b.dot(motion) < -0.98, "{:?}", own.trailing_b);
        assert!(close(own.trailing_b.norm(), 1.0, 1e-12));
        assert!(close(own.advancing_b.norm(), 1.0, 1e-12));
        assert!(close(own.trailing_b.dot(own.advancing_b), 0.0, 1e-12));
        // Against the hub's motion, the blades come forward on the right or on the left.
        // Its thrust, nearly upright, is across the motion.
        assert!(close(own.wind.edgewise_m_s, 40.0_f64.sqrt(), 0.3));
        assert!(own.wind.axial_m_s.abs() < 1.0);
        turns.push(motion.cross(own.advancing_b).z > 0.0);
    }
    // The X500's first two rotors turn one way and its last two the other.
    assert_eq!(turns.len(), 4);
    let right = turns.iter().filter(|own| **own).count();
    assert_eq!(right, 2, "{turns:?}");
}

#[test]
fn the_wing_adds_up_to_the_lift_and_the_roll_of_the_coefficients() {
    let example = include_str!("../../../scenarios/fixed-wing/aerosonde-speeds.toml");
    let other = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
    for (scenario, aircraft) in [(example, AEROSONDE), (other, X8)] {
        let Some((session, carriers)) = flown(scenario, aircraft, 14_000) else {
            assert_eq!(scenario, "a flight");
            continue;
        };
        let Some(strips) = session.loading(&carriers).wing else {
            assert_eq!(scenario, "a flight with a wing");
            continue;
        };
        assert_eq!(strips.strips.len(), STRIPS);
        let lift: f64 = strips.strips.iter().map(|own| own.lift_n_m).sum::<f64>() * strips.width_m;
        // The lift is the air's force but for the drag, which is small, and the propeller's push.
        let down =
            ["north", "east", "down"].map(|axis| shown(&session, &format!("aero_force_{axis}")));
        let force = Vec3::<Body>::from_array(down).norm();
        assert!(close(lift, force, 0.05 * force), "{lift} N of {force} N");
        let roll: f64 = strips
            .strips
            .iter()
            .map(|own| -own.lift_n_m * own.quarter_b.y * strips.width_m)
            .sum();
        assert!(roll.abs() < 0.1 * lift, "{roll} N·m");
        for own in &strips.strips {
            assert!(own.alpha_rad.abs() < 0.3, "{} rad", own.alpha_rad);
        }
    }
}

#[test]
fn the_main_wing_is_the_one_drawn() {
    for (text, span_m, root_m) in [(AEROSONDE, 2.8956, 0.19), (X8, 2.02, 0.5)] {
        let aircraft = airframe(text);
        let Some(wing) = aircraft.as_ref().and_then(MainWing::of) else {
            assert_eq!(text, "an aircraft with a wing");
            continue;
        };
        assert!(close(wing.span_m(), span_m, 0.03), "{} m", wing.span_m());
        let [middle, right, left, past] = [0.0, 0.6, -0.6, 9.0].map(|at| wing.section(at));
        assert!(middle.is_some_and(|own| own.aft_m.norm() > 0.9 * root_m));
        let (right, left) = (
            right.map(|own| own.leading_edge_m),
            left.map(|own| own.leading_edge_m),
        );
        assert!(
            right.is_some_and(|own| close(own.y, 0.6, 1e-9)),
            "{right:?}"
        );
        assert!(left.is_some_and(|own| close(own.y, -0.6, 1e-9)), "{left:?}");
        assert!(past.is_some_and(|own| close(own.leading_edge_m.y, 0.5 * wing.span_m(), 1e-9)));
    }
    assert!(
        airframe(X500)
            .as_ref()
            .is_some_and(|own| MainWing::of(own).is_none())
    );
}

#[test]
fn a_row_has_every_number_in_its_place() {
    let example = include_str!("../../../scenarios/fixed-wing/aerosonde-speeds.toml");
    let Some((session, carriers)) = flown(example, AEROSONDE, 3_000) else {
        assert_eq!("no", "flight");
        return;
    };
    let loading = session.loading(&carriers);
    let mut row = [0.0; LOADING_LEN];
    loading.write(&mut row);
    let at = |index: usize| row.get(index).copied().unwrap_or(f64::INFINITY);
    let rotor = loading.rotors.first().copied().flatten();
    let expected = rotor.map(|own| {
        let first = own.disk.pressure_pa.as_flattened().first();
        let last = own.disk.induced_m_s.as_flattened().last();
        [
            own.disk.root_m,
            own.disk.tip_m,
            own.trailing_b.x,
            own.advancing_b.z,
            own.wind.axial_m_s,
            own.wind.edgewise_m_s,
            first.copied().unwrap_or(f64::NAN),
            last.copied().unwrap_or(f64::NAN),
        ]
    });
    let places = [0, 1, 2, 7, 8, 9, 10, ROTOR_LEN - 1];
    let bits = |values: [f64; 8]| values.map(f64::to_bits);
    assert_eq!(Some(bits(places.map(at))), expected.map(bits));
    assert_eq!(ROTOR_LEN, 10 + 2 * LOADING_RINGS * LOADING_SECTORS);
    // It has one propeller.
    assert!((ROTOR_LEN..4 * ROTOR_LEN).all(|index| at(index).is_nan()));
    let strips = loading.wing.unwrap_or(mjk_sim::loading::WingLoading {
        width_m: f64::NAN,
        strips: Vec::new(),
    });
    let start = 4 * ROTOR_LEN;
    assert!(close(at(start), strips.width_m, 0.0));
    let last = strips.strips.last();
    let found = [0, 1, 2, 3, 4].map(|own| at(start + 1 + (STRIPS - 1) * STRIP_LEN + own));
    let written = last.map(|own| {
        let [x, y, z] = own.quarter_b.to_array();
        [x, y, z, own.lift_n_m, own.alpha_rad]
    });
    assert_eq!(
        Some(found.map(f64::to_bits)),
        written.map(|own| own.map(f64::to_bits))
    );
    let mut empty = [0.0; LOADING_LEN];
    Loading::default().write(&mut empty);
    assert!(empty.iter().all(|value| value.is_nan()));
}

#[test]
fn a_log_has_a_column_for_every_ring_and_strip() {
    let example = include_str!("../../../scenarios/fixed-wing/aerosonde-speeds.toml");
    let Some((mut session, carriers)) = flown(example, AEROSONDE, 10) else {
        assert_eq!("no", "flight");
        return;
    };
    let mut log = LoadingLog::default();
    for time_s in [0.01, 0.02] {
        log.push(time_s, &session.loading(&carriers));
        assert_eq!(session.step(10).ok(), Some(10));
    }
    let names: Vec<&str> = log.channels().iter().map(|own| own.name.as_str()).collect();
    assert_eq!(names.len(), 1 + 1 + 2 * LOADING_RINGS + 2 * STRIPS);
    assert_eq!(
        names.get(..3),
        Some(&["time", "rotor_thrust_0", "rotor_pressure_0_0"][..])
    );
    assert_eq!(names.last(), Some(&"wing_alpha_23"));
    assert!(log.channels().iter().all(|own| own.values.len() == 2));
    let time = log.channels().first().map(|own| own.values.clone());
    assert_eq!(time, Some(vec![Sample(0.01), Sample(0.02)]));
    // The mean over a ring times its area is what the ring carries.
    let disk = session.loading(&carriers).rotors.first().copied().flatten();
    let columns = session.loading(&carriers).logged(0.0);
    let carried: f64 = columns
        .iter()
        .skip(2)
        .zip(disk.map_or([f64::NAN; LOADING_RINGS], |own| own.disk.areas_m2()))
        .map(|((_, _, mean), area_m2)| mean * area_m2 * 24.0)
        .sum();
    let thrust = shown(&session, "rotor_thrust_0");
    assert!(
        close(carried, thrust, 1e-9 * thrust),
        "{carried} N, not {thrust}"
    );
}
