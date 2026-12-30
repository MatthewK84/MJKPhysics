//! What the spread of a wing's lift takes from its shape and its motion, and the log of it (#68).

use mjk_math::{Body, Quat, UnitQuat, Vec3};
use mjk_sim::config::{Airframe, load_airframe};
use mjk_sim::drawing::MainWing;
use mjk_sim::flyable::{AnySession, Flyable};
use mjk_sim::loading::{Carriers, WingLoading};
use mjk_sim::log::Sample;
use mjk_sim::run_log::{ScenarioSource, record_loading};

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8-2018.toml");
const X500: &str = include_str!("../../../airframes/holybro-x500-v2.toml");
const RECTANGLE: &str = include_str!("../../../scenarios/fixed-wing/x8-rectangle.toml");
const HOVER: &str = "schema_version = 1\nkind = \"scenario\"\nname = \"short\"\n\
     airframe = \"a.toml\"\nrotor_model = \"coefficients\"\nduration_s = 0.5\nstart_m = [0.0, 0.0, -10.0]\ncruise_m_s = 2.0\n\
     [[mission]]\nhold = { duration_s = 0.5 }\n\
     [[events]]\npush = { time_s = 0.05, velocity_m_s = [3.0, 0.0, 0.0] }\n";

fn airframe(text: &str) -> Option<Airframe> {
    Some(load_airframe("a.toml", text).ok()?.airframe)
}

/// `scenario` with `aircraft`, about to begin.
fn ready(scenario: &str, aircraft: &str) -> Option<(AnySession, Carriers)> {
    let own = airframe(aircraft)?;
    let flyable = Flyable::load("scenario.toml", scenario).ok()?;
    let session = AnySession::new(&flyable, &own).ok()?;
    Some((session, Carriers::of(&own)))
}

fn close(found: f64, expected: f64, tolerance: f64) -> bool {
    (found - expected).abs() <= tolerance
}

/// The angle of attack at the left tip, near the middle and at the right tip.
fn angles(wing: &WingLoading) -> [f64; 3] {
    let at = |index: usize| wing.strips.get(index).map_or(f64::NAN, |own| own.alpha_rad);
    [at(0), at(12), at(23)]
}

#[test]
fn a_twist_shifts_lift_along_the_wing_and_not_to_the_other_side() {
    let twisted = |degrees: &str| {
        let text = X8.replace(
            "twist = { value = -2,",
            &format!("twist = {{ value = {degrees},"),
        );
        let (session, carriers) = ready(RECTANGLE, &text)?;
        let strips = session.loading(&carriers).wing?.strips;
        Some([strips.first()?.lift_n_m, strips.last()?.lift_n_m])
    };
    let [Some(washed_out), Some(straight), Some(washed_in)] = ["-2", "0", "2"].map(twisted) else {
        assert_eq!("no", "flight");
        return;
    };
    // The noses of the tips go down, and they carry less, by as much as they carry more the other way.
    let less = straight[0] - washed_out[0];
    assert!(less > 0.5 && less < 0.5 * straight[0], "{less} N/m");
    assert!(close(washed_in[0] - straight[0], less, 0.01 * less));
    assert!(close(straight[1] - washed_out[1], less, 1e-4 * less));
}

#[test]
fn a_wing_that_goes_down_meets_the_air_from_farther_below() {
    let Some((mut session, carriers)) = ready(RECTANGLE, X8) else {
        assert_eq!("no", "flight");
        return;
    };
    // Trimmed at 18 m/s without wind, all of the wing meets the same air, from below its nose.
    let start = session.loading(&carriers).wing.map(|own| angles(&own));
    let [left, middle, right] = start.unwrap_or([f64::NAN; 3]);
    assert!(middle > 0.02 && middle < 0.15, "{middle} rad");
    assert!(close(left, right, 1e-6), "{left} and {right} rad");
    // The tips' noses are 2 degrees further down.
    assert!(close(middle - left, 2.0_f64.to_radians(), 0.006), "{left}");
    // Into the first turn it rolls to the right.
    let mut most = [0.0_f64; 2];
    for _ in 0..500 {
        assert_eq!(session.step(100).ok(), Some(100));
        let rate_rad_s = session.snapshot()[11];
        let strips = session.loading(&carriers).wing;
        if rate_rad_s > most[0] {
            let [far_left, _, far_right] = strips.map_or([f64::NAN; 3], |own| angles(&own));
            most = [rate_rad_s, far_right - far_left];
        }
    }
    let [rate_rad_s, apart_rad] = most;
    assert!(rate_rad_s > 0.2, "{rate_rad_s} rad/s");
    // Twice the way of a tip, 0.97 m out, over the airspeed.
    let expected = 2.0 * 0.97 * rate_rad_s / 18.0;
    assert!(
        close(apart_rad, expected, 0.15 * expected),
        "{apart_rad} rad, not {expected}"
    );
}

#[test]
fn a_propeller_behind_the_middle_swings_with_the_tail() {
    let Some((mut session, carriers)) = ready(RECTANGLE, X8) else {
        assert_eq!("no", "flight");
        return;
    };
    // Into the first turn, whose turning its place 0.30 m behind the center of mass adds to.
    let mut most_rad_s = 0.0_f64;
    for _ in 0..400 {
        assert_eq!(session.step(100).ok(), Some(100));
        let [_, _, _, _, vx, vy, vz, w, x, y, z, _, pitch, yaw, ..] = session.snapshot();
        let attitude = UnitQuat::new(Quat::new(w, x, y, z));
        let across = attitude.map(|own| own.inverse().rotate_array([vx, vy, vz]));
        let [_, right, down] = across.unwrap_or([f64::NAN; 3]);
        let expected = libm::hypot(right - 0.30 * yaw, down + 0.30 * pitch);
        let rotors = session.loading(&carriers).rotors;
        let rotor = rotors.first().copied().flatten();
        let found = rotor.map_or(f64::NAN, |own| own.wind.edgewise_m_s);
        assert!(close(found, expected, 1e-9), "{found} m/s, not {expected}");
        // The wind goes back over the disk, against the hub's motion in it, and seen from ahead the
        // propeller turns counterclockwise.
        let motion = Vec3::<Body>::new(0.0, right - 0.30 * yaw, down + 0.30 * pitch) / expected;
        let forward = Vec3::<Body>::new(1.0, 0.0, 0.0);
        let [trailing, advancing] =
            rotor.map_or([Vec3::zero(); 2], |own| [own.trailing_b, own.advancing_b]);
        assert!((trailing + motion).norm() < 1e-6, "{trailing:?}");
        assert!(
            (advancing + forward.cross(motion)).norm() < 1e-6,
            "{advancing:?}"
        );
        assert!(rotor.is_some_and(|own| close(own.disk.tip_m, 0.1778, 1e-12)));
        most_rad_s = most_rad_s.max(libm::hypot(pitch, yaw));
    }
    assert!(most_rad_s > 0.2, "{most_rad_s} rad/s");
}

#[test]
fn a_propeller_at_rest_has_a_disk_too() {
    let bungee = include_str!("../../../scenarios/fixed-wing/x8-bungee.toml");
    let crash = include_str!("../../../scenarios/x500-crash.toml");
    let blades = crash.replace("\"coefficients\"", "\"bemt\"");
    // On the ramp before the cord pulls, and on the ground after the crash.
    for (scenario, aircraft, ticks, tip_m) in [
        (bungee, X8, 0, 0.1778),
        (crash, X500, 12_000, 0.13),
        (&blades, X500, 12_000, 0.13),
    ] {
        let Some((mut session, carriers)) = ready(scenario, aircraft) else {
            assert_eq!(scenario, "a flight");
            continue;
        };
        assert!(session.step(ticks).is_ok());
        let rotors = session.loading(&carriers).rotors;
        for rotor in rotors.iter().filter_map(Option::as_ref) {
            assert!(close(rotor.disk.tip_m, tip_m, 1e-12) && close(rotor.disk.root_m, 0.0, 0.0));
            assert!(close(rotor.disk.thrust_n(), 0.0, 1e-12));
            assert!(close(rotor.wind.edgewise_m_s, 0.0, 1e-3));
            assert!(close(rotor.trailing_b.norm(), 1.0, 1e-12));
            assert!(close(rotor.advancing_b.norm(), 1.0, 1e-12));
            assert!(close(rotor.advancing_b.dot(rotor.trailing_b), 0.0, 1e-12));
        }
        assert!(rotors.iter().all(Option::is_some) && !rotors.is_empty());
    }
}

#[test]
fn the_main_wing_has_the_largest_area_and_is_measured_from_its_own_middle() {
    // A tail longer than the wing, and slender.
    let slender = AEROSONDE
        .replace("length = { value = 0.33,", "length = { value = 1.9,")
        .replace("value = 0.15, unit = \"m\"", "value = 0.05, unit = \"m\"");
    // A center of mass to the right of the middle.
    let aside = AEROSONDE.replace("cg = { value = [0.0, 0.0,", "cg = { value = [0.0, 0.1,");
    for text in [&slender, &aside] {
        assert_ne!(text, AEROSONDE);
        let aircraft = airframe(text);
        let wing = aircraft.as_ref().and_then(MainWing::of);
        let span_m = wing.as_ref().map_or(f64::NAN, MainWing::span_m);
        assert!(close(span_m, 2.8956, 1e-9), "{span_m} m");
    }
    let wing = airframe(&aside).as_ref().and_then(MainWing::of);
    let places = [0.6, -0.6].map(|at| {
        let section = wing.as_ref().and_then(|own| own.section(at));
        section.map_or(f64::NAN, |own| own.leading_edge_m.y)
    });
    let [right_m, left_m] = places;
    assert!(
        close(right_m, 0.5, 1e-9) && close(left_m, -0.7, 1e-9),
        "{places:?} m"
    );
    // Two halves with a gap between them: the middle is the right one's root.
    let apart = AEROSONDE.replace("value = [0.06, 0.0, -0.06]", "value = [0.06, 0.05, -0.06]");
    let halves = airframe(&apart).as_ref().and_then(MainWing::of);
    let root = halves.and_then(|own| own.section(0.0));
    let root_m = root.map_or(f64::NAN, |own| own.leading_edge_m.y);
    assert!(close(root_m, 0.05, 1e-9), "{root_m} m");
}

#[test]
fn a_flight_is_recorded_a_hundred_times_a_second_to_its_end() -> Result<(), String> {
    let source = ScenarioSource {
        scenario_file: "short.toml".to_owned(),
        scenario_text: HOVER.to_owned(),
        airframe_file: "a.toml".to_owned(),
        airframe_text: X500.to_owned(),
        design_text: None,
        terrain: None,
    };
    let log = record_loading(&source, None).map_err(|error| error.to_string())?;
    let (mut session, carriers) = ready(HOVER, X500).ok_or("no flight")?;
    session.step(200).map_err(|error| error.to_string())?;
    let expected = session.loading(&carriers).logged(0.2);
    assert!(log.channels().iter().all(|own| own.values.len() == 51));
    let after = |index: usize| -> Vec<Option<Sample>> {
        let columns = log.channels().iter();
        columns.map(|own| own.values.get(index).copied()).collect()
    };
    let row: Vec<Option<Sample>> = expected
        .iter()
        .map(|(_, _, value)| Some(Sample(*value)))
        .collect();
    assert_eq!(after(20), row);
    let last = log
        .channels()
        .first()
        .and_then(|own| own.values.last().copied());
    assert_eq!(last, Some(Sample(0.5)));
    Ok(())
}
