//! The fixed-wing half of the airframe format (#43): the Aerosonde and the Skywalker X8 load with
//! a source for every number and the values their papers print; whatever cannot be an aircraft is
//! refused with the field at fault; and the generated pages match the files.

use mjk_aero::fixed_wing::{DragTerms, ForceAxes, Lateral, Longitudinal, Stall};
use mjk_aero::rotor::AdvancePolynomials;
use mjk_core::EngineError;
use mjk_math::Vec3;
use mjk_sim::airfoils;
use mjk_sim::config::units::{Quantity, parse_unit, quantities};
use mjk_sim::config::{
    FixedWing, LoadedAirframe, Panel, Servo, Side, Spin, Supply, airframe_page, load_airframe,
};

const AEROSONDE: &str = include_str!("../../../airframes/aerosonde.toml");
const X8: &str = include_str!("../../../airframes/skywalker-x8.toml");
const X8_2018: &str = include_str!("../../../airframes/skywalker-x8-2018.toml");
const VALID_V1: &str = include_str!("fixtures/airframe/valid.toml");

fn load(text: &str) -> Result<LoadedAirframe, EngineError> {
    load_airframe("test.toml", text)
}

fn wings_of(loaded: &LoadedAirframe) -> Option<&FixedWing> {
    loaded.airframe.fixed_wing.as_ref()
}

/// `text` with the first `from` replaced by `to`; the test's own mistake if there is none.
fn edited(text: &str, from: &str, to: &str) -> String {
    assert!(text.contains(from), "nothing to replace: {from}");
    text.replacen(from, to, 1)
}

/// The field and reason `text` is refused with, if it is.
fn refusal(text: &str) -> Option<(String, String)> {
    match load(text) {
        Err(EngineError::Config { path, reason, .. }) => Some((path.to_string(), reason)),
        _ => None,
    }
}

/// Each `(from, to)` change to `text` is refused at `path` for a reason that contains `reason`.
fn check_refusals(text: &str, cases: &[(&str, &str, &str, &str)]) {
    for (from, to, path, reason) in cases {
        let (found_path, found_reason) = refusal(&edited(text, from, to)).unwrap_or_default();
        assert_eq!(&found_path, path, "{from} -> {to}: {found_reason}");
        assert!(
            found_reason.contains(reason),
            "{from} -> {to}: {found_reason}"
        );
    }
}

// ---------------------------------------------------------------- the aircraft

#[test]
fn every_number_of_every_aircraft_has_a_source() {
    for (name, text) in [("aerosonde", AEROSONDE), ("x8", X8), ("x8-2018", X8_2018)] {
        let loaded = load(text).expect(name);
        assert_eq!(loaded.warnings, vec![], "{name}");
        assert!(loaded.parameters.len() > 60, "{name}");
        for record in &loaded.parameters {
            let source = record.source.as_deref();
            assert!(source.is_some(), "{name}: {}", record.path);
            let shapes_the_flight = ["mass", "motors", "supply", "fixed_wing.aerodynamics"]
                .iter()
                .any(|table| record.path.to_string().starts_with(table));
            assert!(
                !shapes_the_flight || source != Some("estimate"),
                "{name}: {} is only an estimate",
                record.path
            );
        }
    }
}

#[test]
fn the_pages_match_the_files() {
    let pages = [
        (
            AEROSONDE,
            include_str!("../../../docs/src/airframes/aerosonde.md"),
        ),
        (
            X8,
            include_str!("../../../docs/src/airframes/skywalker-x8.md"),
        ),
        (
            X8_2018,
            include_str!("../../../docs/src/airframes/skywalker-x8-2018.md"),
        ),
    ];
    for (text, page) in pages {
        assert_eq!(airframe_page(&load(text).expect("loads")), page);
    }
}

#[test]
fn the_aerosonde_is_beard_and_mclains() {
    let loaded = load(AEROSONDE).expect("loads");
    let wings = wings_of(&loaded).expect("wings");
    let c = &wings.coefficients;
    assert_eq!(c.force_axes, ForceAxes::Stability);
    let lift = Longitudinal {
        zero: 0.23,
        alpha: 5.61,
        pitch_rate: 7.95,
        elevator: 0.13,
    };
    let yaw = Lateral {
        zero: 0.0,
        beta: 0.073,
        roll_rate: 0.069,
        yaw_rate: -0.095,
        aileron: -0.011,
        rudder: -0.069,
    };
    let drag = DragTerms {
        zero: 0.043,
        elevator: 0.0135,
        oswald_efficiency: Some(0.9),
        ..DragTerms::default()
    };
    assert_eq!((c.lift, c.yaw, c.drag), (lift, yaw, drag));
    let stall = Stall {
        angle_rad: 0.47,
        sharpness_per_rad: 50.0,
    };
    assert_eq!(c.stall, Some(stall));
    assert!((wings.reference.aspect_ratio() - 2.8956 * 2.8956 / 0.55).abs() < 1e-12);
    let polynomials = loaded.airframe.propellers["p20"].model.polynomials;
    let expected = AdvancePolynomials {
        thrust: [0.09357, -0.06044, -0.1079, 0.0],
        torque: [0.005_23, 0.004_97, -0.01664, 0.0],
    };
    assert_eq!(polynomials, Some(expected));
    assert_eq!(loaded.airframe.supply, Some(Supply { voltage_v: 44.4 }));
    assert_eq!(loaded.airframe.rotors[0].spin, Spin::Ccw);
}

#[test]
fn the_x8_is_low_hansens() {
    let loaded = load(X8).expect("loads");
    let c = &wings_of(&loaded).expect("wings").coefficients;
    let drag = DragTerms {
        zero: 0.058,
        pitch_rate: 0.48,
        thrust: -0.217,
        lift: -0.034,
        lift_squared: 0.225,
        ..DragTerms::default()
    };
    let roll = Lateral {
        zero: 0.007,
        beta: -0.108,
        roll_rate: -0.313,
        yaw_rate: 0.037,
        aileron: 0.102,
        rudder: 0.0,
    };
    let pitch = Longitudinal {
        zero: 0.027,
        alpha: -0.274,
        pitch_rate: -1.608,
        elevator: -0.276,
    };
    assert_eq!((c.drag, c.roll, c.pitch), (drag, roll, pitch));
    assert_eq!((c.force_axes, c.stall), (ForceAxes::Stability, None));
    let motor = loaded.airframe.motors["a40"];
    let kv = motor.kv_rad_s_v.expect("a speed constant");
    assert!((kv * 0.0157 - 1.0).abs() < 1e-15, "one over the back-EMF");
    assert_eq!(motor.no_load_current_a, Some(0.0));
    let servo = Servo {
        natural_frequency_rad_s: 100.0,
        damping: 0.707,
        deadband_rad: 0.0,
        backlash_rad: 0.0,
    };
    assert_eq!(wings_of(&loaded).expect("wings").servos["elevon"], servo);
}

#[test]
fn the_x8_of_2018_is_grytes() {
    let loaded = load(X8_2018).expect("loads");
    let c = &wings_of(&loaded).expect("wings").coefficients;
    let drag = DragTerms {
        zero: 0.0197,
        alpha: 0.0791,
        alpha_squared: 1.06,
        beta: -0.005_84,
        beta_squared: 0.148,
        elevator_squared: 0.0633,
        ..DragTerms::default()
    };
    let side_force = Lateral {
        zero: 0.003_16,
        beta: -0.224,
        roll_rate: -0.137,
        yaw_rate: 0.0839,
        aileron: 0.0433,
        rudder: 0.0,
    };
    assert_eq!((c.drag, c.side_force), (drag, side_force));
    assert_eq!(c.force_axes, ForceAxes::Wind);
    assert!((wings_of(&loaded).expect("wings").reference.chord_m - 0.357).abs() < 1e-15);
}

#[test]
fn wings_and_surfaces_load_in_si() {
    let loaded = load(X8).expect("loads");
    let wings = wings_of(&loaded).expect("wings");
    let main = &wings.wings["main"];
    assert_eq!(main.position_m, Vec3::new(0.36, 0.0, 0.0));
    assert!(main.mirrored && main.incidence_rad.abs() <= 0.0);
    let inner = Panel {
        length_m: 0.15,
        tip_chord_m: 0.42,
        sweep_rad: 45.0_f64.to_radians(),
        dihedral_rad: 0.0,
        twist_rad: 0.0,
    };
    assert_eq!(main.panels[0], inner);
    assert!((main.panels[1].twist_rad + 2.0_f64.to_radians()).abs() < 1e-15);
    let left = &wings.control_surfaces[0];
    assert_eq!((left.side, left.mix), (Some(Side::Left), [1.0, 1.0, 0.0]));
    let right = &wings.control_surfaces[1];
    assert_eq!(
        (right.side, right.mix),
        (Some(Side::Right), [1.0, -1.0, 0.0])
    );
    assert!((left.max_rad - 20.0_f64.to_radians()).abs() < 1e-15);
    assert!((left.min_rad + 20.0_f64.to_radians()).abs() < 1e-15);
    assert_eq!(left.max_rate_rad_s, None);
    assert_eq!(left.servo.as_deref(), Some("elevon"));
}

#[test]
fn optional_parts_load_when_given() {
    let limits =
        "servo = \"elevon\"\nmax_rate = { value = 300, unit = \"deg/s\", source = \"gryte\" }";
    let text = edited(X8, "servo = \"elevon\"", limits);
    let play = "damping = { value = 0.7, unit = \"1\", source = \"gryte\" }\n\
                deadband = { value = 0.5, unit = \"deg\", source = \"gryte\" }\n\
                backlash = { value = 1, unit = \"deg\", source = \"gryte\" }\n#";
    let text = edited(&text, "damping = ", play);
    let root = "mirrored = true\nincidence = { value = 3, unit = \"deg\", source = \"gryte\" }";
    let loaded = load(&edited(&text, "mirrored = true", root)).expect("loads");
    let wings = wings_of(&loaded).expect("wings");
    let rate = wings.control_surfaces[0].max_rate_rad_s.expect("a rate");
    assert!((rate - 300.0_f64.to_radians()).abs() < 1e-12);
    let servo = wings.servos["elevon"];
    assert!((servo.deadband_rad - 0.5_f64.to_radians()).abs() < 1e-15);
    assert!((servo.backlash_rad - 1.0_f64.to_radians()).abs() < 1e-15);
    assert!((wings.wings["main"].incidence_rad - 3.0_f64.to_radians()).abs() < 1e-15);
}

// ---------------------------------------------------------------- refusals

#[test]
fn coefficients_must_fit_the_conventions() {
    check_refusals(
        AEROSONDE,
        &[
            (
                "force_axes = \"stability\"",
                "force_axes = \"body\"",
                "fixed_wing.aerodynamics.force_axes",
                "unknown axes `body`; expected stability or wind",
            ),
            (
                "alpha = { value = 5.61, unit = \"1/rad\"",
                "alpha = { value = 5.61, unit = \"1\"",
                "fixed_wing.aerodynamics.lift.alpha.unit",
                "`1` is not a derivative; use a unit such as 1/rad or 1/deg",
            ),
            (
                "alpha = { value = 5.61",
                "alpha = { value = 0",
                "fixed_wing.aerodynamics.lift.alpha",
                "must be positive",
            ),
            (
                "elevator = { value = -0.99",
                "elevator = { value = 0",
                "fixed_wing.aerodynamics.pitch.elevator",
                "must be negative",
            ),
            (
                "aileron = { value = 0.17",
                "aileron = { value = 0",
                "fixed_wing.aerodynamics.roll.aileron",
                "must be positive",
            ),
            (
                "rudder = { value = -0.069",
                "rudder = { value = 0.069",
                "fixed_wing.aerodynamics.yaw.rudder",
                "must not be positive",
            ),
        ],
    );
}

#[test]
fn drag_and_stall_must_be_possible() {
    check_refusals(
        AEROSONDE,
        &[
            (
                "zero = { value = 0.043",
                "zero = { value = 0",
                "fixed_wing.aerodynamics.drag.zero.value",
                "must be positive",
            ),
            (
                "oswald_efficiency = { value = 0.9",
                "oswald_efficiency = { value = 0",
                "fixed_wing.aerodynamics.drag.oswald_efficiency.value",
                "must be positive",
            ),
            (
                "angle = { value = 0.47",
                "angle = { value = 1.5707963267948966",
                "fixed_wing.aerodynamics.stall.angle.value",
                "must be below 90 degrees",
            ),
            (
                "sharpness = { value = 50.0",
                "sharpness = { value = 0",
                "fixed_wing.aerodynamics.stall.sharpness.value",
                "must be positive",
            ),
        ],
    );
}

#[test]
fn a_reference_area_must_fit_the_wing() {
    // Chord times span is 0.549990 m²; the area may be from half to twice that.
    for area in ["0.276", "1.099"] {
        let text = edited(
            AEROSONDE,
            "area = { value = 0.55",
            &format!("area = {{ value = {area}"),
        );
        assert!(load(&text).is_ok(), "{area}");
    }
    for area in ["0.274", "1.101"] {
        let text = edited(
            AEROSONDE,
            "area = { value = 0.55",
            &format!("area = {{ value = {area}"),
        );
        let expected = format!("{area} m² does not fit a chord times span of 0.54999 m²");
        assert_eq!(
            refusal(&text),
            Some(("fixed_wing.reference.area".to_owned(), expected))
        );
    }
}

#[test]
fn wings_must_be_possible() {
    let main = "fixed_wing.wings.main";
    let panel = |field: &str| format!("{main}.panels[0].{field}.value");
    let angles = [
        ("sweep", "80", "80.001"),
        ("sweep", "-80", "-80.001"),
        ("dihedral", "90", "90.001"),
        ("twist", "-45", "-45.001"),
    ];
    let length = "length = { value = 1.4478, unit = \"m\", source = \"mavsim\" }";
    for (field, allowed, beyond) in angles {
        let with = |angle: &str| {
            let line = format!(
                "{length}\n{field} = {{ value = {angle}, unit = \"deg\", source = \"estimate\" }}"
            );
            edited(AEROSONDE, length, &line)
        };
        assert!(load(&with(allowed)).is_ok(), "{field} {allowed}");
        let (path, reason) = refusal(&with(beyond)).expect("refused");
        assert_eq!(path, panel(field));
        assert!(reason.starts_with("must be between -"), "{reason}");
    }
    check_refusals(
        AEROSONDE,
        &[
            (
                "airfoil = \"naca4412\"",
                "airfoil = \"clark-y\"",
                "fixed_wing.wings.main.airfoil",
                "unknown airfoil `clark-y`; give naca and four digits",
            ),
            (
                "root_chord = { value = 0.18994",
                "root_chord = { value = 0",
                "fixed_wing.wings.main.root_chord.value",
                "must be positive",
            ),
            (
                "length = { value = 1.4478",
                "length = { value = 0",
                "fixed_wing.wings.main.panels[0].length.value",
                "must be positive",
            ),
            (
                "tip_chord = { value = 0.18994",
                "tip_chord = { value = 0",
                "fixed_wing.wings.main.panels[0].tip_chord.value",
                "must be positive",
            ),
        ],
    );
}

#[test]
fn a_wing_has_one_to_eight_panels() {
    let panel = "\n[[fixed_wing.wings.main.panels]]\n\
                 length = { value = 0.1, unit = \"m\", source = \"estimate\" }\n\
                 tip_chord = { value = 0.1, unit = \"m\", source = \"estimate\" }\n";
    let anchor = "# The inverted V-tail";
    let with = |extra: usize| {
        edited(
            AEROSONDE,
            anchor,
            &format!("{}{anchor}", panel.repeat(extra)),
        )
    };
    assert!(load(&with(7)).is_ok());
    let at = "fixed_wing.wings.main.panels".to_owned();
    let nine = "a wing needs 1 to 8 panels; found 9".to_owned();
    assert_eq!(refusal(&with(8)), Some((at.clone(), nine)));
    let start = AEROSONDE
        .find("[[fixed_wing.wings.main.panels]]")
        .expect("panels");
    let end = AEROSONDE.find(anchor).expect("the tail");
    let bare = format!("{}{}", &AEROSONDE[..start], &AEROSONDE[end..]);
    let empty = edited(
        &bare,
        "airfoil = \"naca4412\"",
        "airfoil = \"naca4412\"\npanels = []",
    );
    let reason = "a wing needs 1 to 8 panels; found 0".to_owned();
    assert_eq!(refusal(&empty), Some((at, reason)));
}

#[test]
fn a_section_is_a_four_digit_naca_or_built_in() {
    for name in ["naca2412", "naca0010", "naca0001", "e63"] {
        assert!(airfoils::is_section(name), "{name}");
    }
    for name in [
        "naca2400",
        "naca241",
        "naca24120",
        "naca24a2",
        "2412",
        "",
        "E63",
    ] {
        assert!(!airfoils::is_section(name), "{name}");
    }
}

/// The path of `field` of the first control surface.
fn first_surface(field: &str) -> String {
    format!("fixed_wing.control_surfaces[0].{field}")
}

#[test]
fn control_surfaces_must_be_on_a_wing() {
    let at = first_surface;
    let cases = [
        (
            "name = \"left aileron\"",
            "name = \" \"",
            at("name"),
            "must not be empty",
        ),
        (
            "wing = \"main\"",
            "wing = \"delta\"",
            at("wing"),
            "no entry `delta` in [fixed_wing.wings]",
        ),
        (
            "side = \"left\"\n",
            "",
            at("side"),
            "missing: the wing is mirrored",
        ),
        (
            "inner = { value = 0.55",
            "inner = { value = -0.01",
            at("inner.value"),
            "must be from 0 to 1; found -0.01",
        ),
        (
            "outer = { value = 0.95",
            "outer = { value = 1.01",
            at("outer.value"),
            "must be from 0 to 1; found 1.01",
        ),
        (
            "outer = { value = 0.95",
            "outer = { value = 0.55",
            at("outer.value"),
            "must be beyond the inner end at 0.55; found 0.55",
        ),
        (
            "chord_fraction = { value = 0.25",
            "chord_fraction = { value = 0",
            at("chord_fraction.value"),
            "must be positive",
        ),
    ];
    for (from, to, path, reason) in cases {
        check_refusals(AEROSONDE, &[(from, to, path.as_str(), reason)]);
    }
}

#[test]
fn control_surfaces_must_be_able_to_move() {
    let at = first_surface;
    let cases = [
        (
            "min_deflection = { value = -25",
            "min_deflection = { value = 1",
            at("min_deflection.value"),
            "must not be above zero",
        ),
        (
            "max_deflection = { value = 25",
            "max_deflection = { value = -1",
            at("max_deflection.value"),
            "must not be below zero",
        ),
        (
            "mix = { value = [0, 1, 0]",
            "mix = { value = [0, 0, 0]",
            at("mix.value"),
            "moves for no control",
        ),
    ];
    for (from, to, path, reason) in cases {
        check_refusals(AEROSONDE, &[(from, to, path.as_str(), reason)]);
    }
    let one_way = edited(
        AEROSONDE,
        "min_deflection = { value = -25",
        "min_deflection = { value = 0",
    );
    assert!(load(&one_way).is_ok(), "one way is enough");
    let still = edited(
        &one_way,
        "max_deflection = { value = 25",
        "max_deflection = { value = 0",
    );
    let reason = "the surface cannot move: both limits are zero".to_owned();
    assert_eq!(refusal(&still), Some((at("max_deflection.value"), reason)));
}

#[test]
fn a_fin_has_no_sides() {
    let fin = edited(
        AEROSONDE,
        "mirrored = true\nairfoil = \"naca0010\"",
        "mirrored = false\nairfoil = \"naca0010\"",
    );
    let reason = "the wing is not mirrored, so it has no sides".to_owned();
    assert_eq!(
        refusal(&fin),
        Some(("fixed_wing.control_surfaces[2].side".to_owned(), reason))
    );
    let bare = fin
        .replace("wing = \"tail\"\nside = \"left\"", "wing = \"tail\"")
        .replace("wing = \"tail\"\nside = \"right\"", "wing = \"tail\"");
    let loaded = load(&bare).expect("loads");
    assert_eq!(
        wings_of(&loaded).expect("wings").control_surfaces[2].side,
        None
    );
    let page = airframe_page(&loaded);
    assert!(page.contains("| `tail` | no | `naca0010` |"));
    assert!(page.contains("| left ruddervator | `tail` | — |"));
}

#[test]
fn every_control_the_coefficients_have_needs_a_surface() {
    let at = "fixed_wing.control_surfaces";
    let without = |name: &str, changes: &[(&str, &str)]| {
        let text = changes
            .iter()
            .fold(AEROSONDE.to_owned(), |text, (from, to)| {
                text.replace(from, to)
            });
        let expected = format!("no surface moves for the {name}");
        assert_eq!(refusal(&text), Some((at.to_owned(), expected)));
    };
    without(
        "elevator",
        &[("[1, 0, -1]", "[0, 0, -1]"), ("[1, 0, 1]", "[0, 0, 1]")],
    );
    without(
        "aileron",
        &[("[0, 1, 0]", "[0, 0, 1]"), ("[0, -1, 0]", "[0, 0, 1]")],
    );
    without(
        "rudder",
        &[("[1, 0, -1]", "[1, 0, 0]"), ("[1, 0, 1]", "[1, 0, 0]")],
    );
}

#[test]
fn servos_must_exist_and_respond() {
    check_refusals(
        X8,
        &[
            (
                "servo = \"elevon\"",
                "servo = \"flap\"",
                "fixed_wing.control_surfaces[0].servo",
                "no entry `flap` in [fixed_wing.servos]",
            ),
            (
                "natural_frequency = { value = 100",
                "natural_frequency = { value = 0",
                "fixed_wing.servos.elevon.natural_frequency.value",
                "must be positive",
            ),
            (
                "damping = { value = 0.707",
                "damping = { value = 0",
                "fixed_wing.servos.elevon.damping.value",
                "must be positive",
            ),
        ],
    );
    let idle = X8.replace("servo = \"elevon\"\n", "");
    let warnings = load(&idle).expect("loads").warnings;
    let shown: Vec<String> = warnings.iter().map(ToString::to_string).collect();
    assert_eq!(
        shown,
        ["fixed_wing.servos.elevon: no control surface uses it"]
    );
}

#[test]
fn an_airframe_with_wings_needs_no_lift_from_its_rotors() {
    // A propeller that names its thrust may name one far below the weight.
    let weak = "blades = { value = 2, unit = \"1\", source = \"estimate\" }\n\
                max_thrust = { value = 1, unit = \"N\", source = \"estimate\" }";
    let blades = "blades = { value = 2, unit = \"1\", source = \"estimate\" }";
    assert!(load(&edited(AEROSONDE, blades, weak)).is_ok());
    let thrust = "max_thrust = { value = 2, unit = \"kgf\", source = \"sheet\" }";
    let (path, reason) = refusal(&edited(VALID_V1, thrust, "")).expect("refused");
    assert_eq!(path, "propellers.p10.max_thrust");
    assert!(
        reason.starts_with("missing: an airframe without wings"),
        "{reason}"
    );
}

#[test]
fn version_1_has_no_wings_and_no_supply() {
    let winged = edited(AEROSONDE, "schema_version = 2", "schema_version = 1");
    let reason = "needs `schema_version = 2`".to_owned();
    assert_eq!(
        refusal(&winged),
        Some(("fixed_wing".to_owned(), reason.clone()))
    );
    let supply = "\n[supply]\nvoltage = { value = 12, unit = \"V\", source = \"sheet\" }\n";
    let old = format!("{VALID_V1}{supply}");
    assert_eq!(refusal(&old), Some(("supply".to_owned(), reason)));
    let new = edited(&old, "schema_version = 1", "schema_version = 2");
    let supplied = load(&new).expect("loads").airframe.supply;
    assert_eq!(supplied, Some(Supply { voltage_v: 12.0 }));
}

#[test]
fn version_1_has_no_polynomials_and_no_back_emf() {
    let terms = "{ value = [0.1, 0, 0, 0], unit = \"1\", source = \"sheet\" }";
    let polynomials =
        format!("\n[propellers.p10.polynomials]\nthrust = {terms}\ntorque = {terms}\n");
    let motor = "\n[motors.spare]\n\
                 back_emf = { value = 0.01, unit = \"V s/rad\", source = \"sheet\" }\n\
                 resistance = { value = 0.1, unit = \"ohm\", source = \"sheet\" }\n\
                 no_load_current = { value = 0, unit = \"A\", source = \"sheet\" }\n";
    let cases = [
        (polynomials.as_str(), "propellers.p10.polynomials"),
        (motor, "motors.spare.back_emf"),
    ];
    for (table, path) in cases {
        let old = format!("{VALID_V1}{table}");
        let expected = (path.to_owned(), "needs `schema_version = 2`".to_owned());
        assert_eq!(refusal(&old), Some(expected));
        let new = edited(&old, "schema_version = 1", "schema_version = 2");
        assert!(load(&new).is_ok(), "{path}");
    }
}

#[test]
fn the_power_has_one_source_and_the_motor_one_constant() {
    let battery = "[battery]\n\
        cells = { value = 4, unit = \"1\", source = \"mavsim\" }\n\
        capacity = { value = 5, unit = \"Ah\", source = \"mavsim\" }\n\
        [[battery.ocv]]\n\
        soc = { value = 0, unit = \"1\", source = \"mavsim\" }\n\
        voltage = { value = 3.3, unit = \"V\", source = \"mavsim\" }\n\
        [[battery.ocv]]\n\
        soc = { value = 1, unit = \"1\", source = \"mavsim\" }\n\
        voltage = { value = 4.2, unit = \"V\", source = \"mavsim\" }\n\n[supply]";
    let both = "back_emf = { value = 0.07, unit = \"V s/rad\", source = \"mavsim\" }\nkv = ";
    check_refusals(
        AEROSONDE,
        &[
            (
                "[supply]",
                battery,
                "supply",
                "give a battery or a supply, not both",
            ),
            (
                "kv = ",
                both,
                "motors.kv145",
                "give kv or back_emf, not both",
            ),
            (
                "voltage = { value = 44.4",
                "voltage = { value = 0",
                "supply.voltage.value",
                "must be positive",
            ),
            (
                "no_load_current = { value = 1.5",
                "no_load_current = { value = -1.5",
                "motors.kv145.no_load_current.value",
                "must not be negative; found -1.5",
            ),
        ],
    );
}

#[test]
fn a_propeller_of_polynomials_thrusts_at_rest() {
    let polynomials = "propellers.p20.polynomials";
    let (thrust, torque) = (
        format!("{polynomials}.thrust.value[0]"),
        format!("{polynomials}.torque.value[0]"),
    );
    check_refusals(
        AEROSONDE,
        &[
            (
                "[0.09357, -0.06044",
                "[0.0, -0.06044",
                thrust.as_str(),
                "the constant term must be positive",
            ),
            (
                "[0.005230,",
                "[-0.005230,",
                torque.as_str(),
                "the constant term must be positive",
            ),
        ],
    );
    let bare = AEROSONDE.replace(
        "[propellers.p20.polynomials]",
        "[propellers.other.polynomials]",
    );
    assert!(
        load(&bare).is_err(),
        "an electric motor needs an inertia or polynomials"
    );
}

/// Each of a polynomial's four terms is checked, and named when it is wrong.
#[test]
fn every_term_of_a_polynomial_must_be_finite() {
    let terms = "[0.09357, -0.06044, -0.1079, 0.0], unit = \"1\",";
    let uncertain = format!("{terms} uncertainty = [0.001, 0.0, 0.0, -0.002],");
    let thrust = |entry: &str| format!("propellers.p20.polynomials.thrust.{entry}");
    let (third, last) = (thrust("value[2]"), thrust("uncertainty[3]"));
    check_refusals(
        AEROSONDE,
        &[
            (
                "-0.1079,",
                "nan,",
                third.as_str(),
                "must be finite; found NaN",
            ),
            (
                terms,
                uncertain.as_str(),
                last.as_str(),
                "an uncertainty must be finite and not negative; found -0.002",
            ),
        ],
    );
}

#[test]
fn the_new_quantities_convert_by_their_definitions() {
    let cases: [(Quantity, &str, f64); 4] = [
        (
            quantities::PER_ANGLE,
            "1/deg",
            180.0 / core::f64::consts::PI,
        ),
        (quantities::PER_ANGLE, "1/rad", 1.0),
        (quantities::PER_ANGLE_SQUARED, "1/rad^2", 1.0),
        (
            quantities::BACK_EMF,
            "V/rpm",
            60.0 / (2.0 * core::f64::consts::PI),
        ),
    ];
    for (quantity, text, factor) in cases {
        let unit = parse_unit(text).expect(text);
        assert_eq!(unit.dimension, quantity.dimension, "{text}");
        assert!((unit.factor / factor - 1.0).abs() < 1e-15, "{text}");
    }
}
