//! The airframe format (#18): units convert exactly and are checked against each field's
//! quantity; every part of an airframe loads into SI values or is refused with the field at
//! fault; and the generated page lists every parameter with its source.

use mjk_contact::{Shape, Spring};
use mjk_core::EngineError;
use mjk_math::Vec3;
use mjk_sim::config::units::{Dimension, UnitError, parse_unit, quantities};
use mjk_sim::config::{
    Braking, FrameMaterial, LandingGear, LoadedAirframe, Spin, airframe_page, load_airframe, plain,
    significant, thrust_to_weight,
};

const VALID: &str = include_str!("fixtures/airframe/valid.toml");
const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const EXAMPLE_PAGE: &str = include_str!("../../../docs/src/airframes/example-quadrotor.md");

/// The valid fixture with each `(from, to)` replacement made, or `None` if a `from` is missing.
fn edited(changes: &[(&str, &str)]) -> Option<String> {
    changes
        .iter()
        .try_fold(VALID.to_owned(), |text, (from, to)| {
            text.contains(from).then(|| text.replacen(from, to, 1))
        })
}

/// The valid fixture with `extra` appended.
fn extended(extra: &str) -> String {
    format!("{VALID}{extra}")
}

fn load(text: &str) -> Result<LoadedAirframe, EngineError> {
    load_airframe("test.toml", text)
}

/// The field and reason a document is refused with, if it is.
fn refusal(text: Option<String>) -> Option<(String, String)> {
    match load(&text?) {
        Err(EngineError::Config { path, reason, .. }) => Some((path.to_string(), reason)),
        _ => None,
    }
}

fn refused(path: &str, reason: &str) -> (String, String) {
    (path.to_owned(), reason.to_owned())
}

// ---------------------------------------------------------------- units

#[test]
fn units_convert_by_their_definitions() {
    let cases = [
        ("kg", 1.0),
        ("g", 1e-3),
        ("in", 0.0254),
        ("ft", 0.3048),
        ("lb", 0.453_592_37),
        ("oz", 0.028_349_523_125),
        ("gf", 9.806_65e-3),
        ("kgf", 9.806_65),
        ("lbf", 4.448_221_615_260_5),
        ("mAh", 3.6),
        ("Ah", 3600.0),
        ("min", 60.0),
        ("h", 3600.0),
        ("us", 1e-6),
        ("µs", 1e-6),
        ("mohm", 1e-3),
        ("Ω", 1.0),
        ("g cm^2", 1e-7),
        ("1/s", 1.0),
        ("mm^-1", 1e3),
        ("rev", 2.0 * core::f64::consts::PI),
        ("deg", core::f64::consts::PI / 180.0),
        ("rpm/V", 2.0 * core::f64::consts::PI / 60.0),
    ];
    for (text, factor) in cases {
        let unit = parse_unit(text).expect(text);
        assert!(
            (unit.factor / factor - 1.0).abs() <= 2.0 * f64::EPSILON,
            "{text}: {}",
            unit.factor
        );
    }
}

#[test]
fn spellings_of_one_unit_agree() {
    for text in ["kg·m²", "kg*m^2", "kg  m^2", "m^2 kg", "kg m m"] {
        assert_eq!(parse_unit(text), parse_unit("kg m^2"), "{text}");
    }
    assert_eq!(parse_unit("m³"), parse_unit("m^3"));
    assert_eq!(
        parse_unit("rad/s/V"),
        parse_unit("rad/(s V)").or(parse_unit("rad/s/V"))
    );
    let torque_per_rate = parse_unit("N m s/rad").expect("parses");
    assert_eq!(torque_per_rate.dimension, Dimension([2, 1, -1, 0, -1]));
}

#[test]
fn quantities_have_the_dimensions_of_their_units() {
    let cases = [
        (quantities::MASS_KG, "lb"),
        (quantities::LENGTH_M, "ft"),
        (quantities::AREA_M2, "cm^2"),
        (quantities::INERTIA_KG_M2, "g cm^2"),
        (quantities::FORCE_N, "lbf"),
        (quantities::TIME_S, "ms"),
        (quantities::RATE_PER_S, "Hz"),
        (quantities::ANGLE_RAD, "deg"),
        (quantities::CURRENT_A, "mA"),
        (quantities::RESISTANCE_OHM, "mohm"),
        (quantities::CHARGE_C, "mAh"),
        (quantities::SPEED_CONSTANT, "rpm/V"),
        (quantities::PURE, "1"),
    ];
    for (quantity, unit) in cases {
        assert_eq!(
            parse_unit(unit).map(|u| u.dimension),
            Ok(quantity.dimension),
            "{unit}"
        );
    }
    // A changing magnetic field induces a voltage around the area that it goes through.
    assert_eq!(
        parse_unit("uT").map(|u| u.dimension),
        parse_unit("V s/m^2").map(|u| u.dimension)
    );
    assert_ne!(
        parse_unit("rpm").map(|u| u.dimension),
        parse_unit("Hz").map(|u| u.dimension),
        "an rpm is not a Hz"
    );
}

#[test]
fn malformed_units_are_named() {
    let cases = [
        ("stone", UnitError::Unknown("stone".to_owned())),
        ("kg/", UnitError::Empty),
        ("", UnitError::Empty),
        ("m^0", UnitError::Power("m^0".to_owned())),
        ("m^x", UnitError::Power("m^x".to_owned())),
        ("m^10", UnitError::Power("m^10".to_owned())),
        ("Kg", UnitError::Unknown("Kg".to_owned())),
    ];
    for (text, error) in cases {
        assert_eq!(parse_unit(text), Err(error), "{text}");
    }
    assert_eq!(
        UnitError::Power("m^x".to_owned()).to_string(),
        "`m^x`: a power is a nonzero integer, as in m^2 or s^-1"
    );
    assert_eq!(
        UnitError::Empty.to_string(),
        "an empty unit; write 1 for a pure number"
    );
}

#[test]
fn dimensions_display_in_base_units() {
    assert_eq!(Dimension([1, 1, -2, 0, 0]).to_string(), "kg·m·s⁻²");
    assert_eq!(Dimension([0, 0, -1, 0, 0]).to_string(), "s⁻¹");
    assert_eq!(Dimension([2, 1, -1, 0, -1]).to_string(), "kg·m²·s⁻¹·rad⁻¹");
    assert_eq!(Dimension([0, 0, 0, 10, 0]).to_string(), "A¹⁰");
    assert_eq!(Dimension([4, 5, 6, 7, 8]).to_string(), "kg⁵·m⁴·s⁶·A⁷·rad⁸");
    assert_eq!(Dimension([0, 0, -9, 0, 3]).to_string(), "s⁻⁹·rad³");
    assert_eq!(Dimension::NONE.to_string(), "1");
}

#[test]
fn numbers_are_shown_as_written_and_to_six_figures() {
    assert_eq!(plain(920.0), "920");
    assert_eq!(plain(0.117), "0.117");
    let cases = [
        (0.0, "0"),
        (1.108, "1.108"),
        (96.342_174_710_087_39, "96.3422"),
        (-0.035, "-0.035"),
        (0.000_123_456_7, "0.000123457"),
        (0.000_012_345, "1.2345e-5"),
        (123_456.7, "123457"),
        (1_234_567.0, "1.23457e6"),
        (10_800.0, "10800"),
        (f64::NAN, "NaN"),
    ];
    for (value, text) in cases {
        assert_eq!(significant(value), text, "{value}");
    }
}

// ---------------------------------------------------------------- parameters

/// Checks that `text` is refused at `path` with a reason containing `fragment`.
fn assert_refused(text: Option<String>, path: &str, fragment: &str) {
    let found = refusal(text);
    assert_eq!(
        found.as_ref().map(|(at, _)| at.as_str()),
        Some(path),
        "{found:?}"
    );
    let reason = found.map(|(_, reason)| reason).unwrap_or_default();
    assert!(reason.contains(fragment), "{reason:?} lacks {fragment:?}");
}

#[test]
fn parameters_need_a_unit_of_the_right_quantity() {
    assert_refused(
        edited(&[(
            "cg = { value = [0.0, 0.0, 0.01], unit = \"m\", source = \"sheet\" }",
            "cg = [0.0, 0.0, 0.01]",
        )]),
        "mass.cg",
        mjk_sim::config::MISSING_UNIT,
    );
    assert_refused(
        edited(&[("unit = \"kg m^2\"", "unit = \"kg m\"")]),
        "mass.inertia.unit",
        "`kg m` is not a moment of inertia; use a unit such as kg m^2 or g cm^2",
    );
    assert_refused(
        edited(&[("unit = \"kg m^2\"", "unit = \"kg m^\"")]),
        "mass.inertia.unit",
        "`m^`: a power is a nonzero integer, as in m^2 or s^-1",
    );
    assert_refused(
        edited(&[(
            "value = 1.5, unit = \"kg\", source = \"sheet\"",
            "value = 1.5, unit = \"kg\", source = \"sheet\", note = \"x\"",
        )]),
        "mass.mass.note",
        "unknown field `note`, expected one of `value`, `unit`, `source`, `uncertainty`",
    );
}

#[test]
fn uncertainties_must_be_finite_and_not_negative() {
    assert_refused(
        edited(&[(
            "source = \"sheet\" }\ncg",
            "source = \"sheet\", uncertainty = -0.1 }\ncg",
        )]),
        "mass.mass.uncertainty",
        "an uncertainty must be finite and not negative; found -0.1",
    );
    assert_refused(
        edited(&[(
            "[0.0, 0.0, 0.01], unit = \"m\", source = \"sheet\"",
            "[0.0, 0.0, 0.01], unit = \"m\", source = \"sheet\", uncertainty = [0.0, inf, 0.0]",
        )]),
        "mass.cg.uncertainty[1]",
        "an uncertainty must be finite and not negative; found inf",
    );
}

#[test]
fn uncertainties_are_recorded_in_the_unit_of_the_value() {
    let text = edited(&[(
        "max_thrust = { value = 2, unit = \"kgf\", source = \"sheet\" }",
        "max_thrust = { value = 2, unit = \"kgf\", source = \"sheet\", uncertainty = 0.1 }",
    )])
    .expect("edits");
    let loaded = load(&text).expect("loads");
    let record = loaded
        .parameters
        .iter()
        .find(|record| record.path.to_string() == "propellers.p10.max_thrust")
        .expect("recorded");
    assert_eq!(record.uncertainty.as_deref(), Some("0.1"));
    assert_eq!(record.si, "19.6133 N");
    assert_eq!(record.value, "2");
    assert_eq!(record.unit, "kgf");
    assert_eq!(record.source.as_deref(), Some("sheet"));
}

#[test]
fn counts_have_unit_1_and_are_at_least_one() {
    assert_eq!(
        refusal(edited(&[(
            "blades = { value = 2, unit = \"1\"",
            "blades = { value = 2, unit = \"mm\""
        )])),
        Some(refused(
            "propellers.p10.blades.unit",
            "a count has unit `1`; found `mm`"
        ))
    );
    assert_eq!(
        refusal(edited(&[(
            "blades = { value = 2,",
            "blades = { value = 0,"
        )])),
        Some(refused("propellers.p10.blades.value", "must be at least 1"))
    );
    assert_eq!(
        refusal(edited(&[(
            "blades = { value = 2, unit = \"1\", source = \"sheet\"",
            "blades = { value = 2, unit = \"1\", source = \"web\""
        )])),
        Some(refused(
            "propellers.p10.blades.source",
            "no entry `web` in [sources]"
        ))
    );
}

// ---------------------------------------------------------------- sources

#[test]
fn sources_need_a_title_and_unused_ones_are_reported() {
    assert_eq!(
        refusal(edited(&[(
            "title = \"Example data sheet\"",
            "title = \" \""
        )])),
        Some(refused("sources.sheet.title", "must not be empty"))
    );
    let text = edited(&[(
        "[sources.sheet]",
        "[sources.unused]\ntitle = \"Never cited\"\nyear = 2015\n\n[sources.sheet]",
    )])
    .expect("edits");
    let loaded = load(&text).expect("loads");
    let warnings: Vec<String> = loaded.warnings.iter().map(ToString::to_string).collect();
    assert_eq!(warnings, ["sources.unused: no parameter cites this source"]);
}

#[test]
fn a_citation_lists_what_is_known() {
    let text = edited(&[(
        "title = \"Example data sheet\"",
        "title = \"Motor datasheet\"\nauthor = \"Example Motors\"\nyear = 2024\ndoi = \"10.0000/example\"\nurl = \"https://example.com/datasheet\"\nnote = \"Table 2.\"",
    )])
    .expect("edits");
    let loaded = load(&text).expect("loads");
    assert_eq!(
        loaded.config.sources["sheet"].citation(),
        "Motor datasheet, Example Motors, 2024, doi:10.0000/example, \
         <https://example.com/datasheet>. Table 2."
    );
    let bare = load(VALID).expect("loads");
    assert_eq!(
        bare.config.sources["sheet"].citation(),
        "Example data sheet."
    );
}

// ---------------------------------------------------------------- mass

const PARTS: &str = "[[mass.components]]
name = \"body\"
mass = { value = 1, unit = \"kg\", source = \"sheet\" }
position = { value = [0, 0, 0], unit = \"m\", source = \"sheet\" }
shape = \"box\"
size = { value = [0.2, 0.1, 0.1], unit = \"m\", source = \"sheet\" }

[[mass.components]]
name = \"battery\"
mass = { value = 0.5, unit = \"kg\", source = \"sheet\" }
position = { value = [0, 0, 0.06], unit = \"m\", source = \"sheet\" }
shape = \"point\"
";

/// The valid fixture with its direct mass table replaced by `parts`.
fn with_parts(parts: &str) -> Option<String> {
    let start = VALID.find("[mass]")?;
    let end = VALID.find("[[rotors]]")?;
    Some(format!("{}{parts}\n{}", &VALID[..start], &VALID[end..]))
}

#[test]
fn mass_can_be_built_up_from_parts() {
    let loaded = load(&with_parts(PARTS).expect("edits")).expect("loads");
    let mass = &loaded.airframe.mass;
    assert!((mass.mass_kg() - 1.5).abs() < 1e-15);
    assert!((mass.cg_m().z - 0.02).abs() < 1e-15);
    // Box about its center, plus each part's offset from the combined center of mass.
    let [ixx, iyy, izz] = mass.inertia_kg_m2().diagonal();
    let offsets = 1.0 * 0.02 * 0.02 + 0.5 * 0.04 * 0.04;
    assert!((ixx - ((0.01 + 0.01) / 12.0 + offsets)).abs() < 1e-15);
    assert!((iyy - ((0.04 + 0.01) / 12.0 + offsets)).abs() < 1e-15);
    assert!((izz - (0.04 + 0.01) / 12.0).abs() < 1e-15);
}

#[test]
fn a_part_turned_by_its_orientation_swaps_its_inertia() {
    let turned = PARTS.replace(
        "size = { value = [0.2, 0.1, 0.1], unit = \"m\", source = \"sheet\" }",
        "size = { value = [0.2, 0.1, 0.1], unit = \"m\", source = \"sheet\" }\norientation = { value = [0, 0, 90], unit = \"deg\", source = \"sheet\" }",
    );
    let straight = load(&with_parts(PARTS).expect("edits")).expect("loads");
    let rotated = load(&with_parts(&turned).expect("edits")).expect("loads");
    let [ixx, iyy, _] = straight.airframe.mass.inertia_kg_m2().diagonal();
    let [jxx, jyy, _] = rotated.airframe.mass.inertia_kg_m2().diagonal();
    let offsets = 1.0 * 0.02 * 0.02 + 0.5 * 0.04 * 0.04;
    assert!(((jxx - offsets) - (iyy - offsets)).abs() < 1e-15);
    assert!(((jyy - offsets) - (ixx - offsets)).abs() < 1e-15);
}

#[test]
fn parts_need_the_fields_of_their_shape_and_no_others() {
    let cases = [
        (
            PARTS.replace(
                "size = { value = [0.2, 0.1, 0.1], unit = \"m\", source = \"sheet\" }\n",
                "",
            ),
            "mass.components[0].size",
            "a box needs a size",
        ),
        (
            PARTS.replace(
                "shape = \"point\"",
                "shape = \"point\"\nradius = { value = 1, unit = \"m\", source = \"sheet\" }",
            ),
            "mass.components[1].radius",
            "a point has no radius",
        ),
        (
            PARTS.replace(
                "shape = \"point\"",
                "shape = \"cylinder\"\nradius = { value = 1, unit = \"m\", source = \"sheet\" }",
            ),
            "mass.components[1].length",
            "a cylinder needs a length",
        ),
        (
            PARTS.replace("name = \"body\"", "name = \"\""),
            "mass.components[0].name",
            "must not be empty",
        ),
        (
            PARTS.replace(
                "size = { value = [0.2, 0.1, 0.1]",
                "size = { value = [0.2, -0.1, 0.1]",
            ),
            "mass.components[0]",
            "dimensions must be finite and not negative; found -0.1",
        ),
        (
            PARTS.replace("mass = { value = 0.5,", "mass = { value = -0.5,"),
            "mass.components[1].mass.value",
            "mass must be positive and finite; found -0.5",
        ),
    ];
    for (parts, path, reason) in cases {
        let (found_path, found_reason) = refusal(with_parts(&parts)).expect("refused");
        assert_eq!(found_path, path);
        assert!(found_reason.contains(reason), "{found_reason}");
    }
}

#[test]
fn a_cylinder_part_loads() {
    let parts = PARTS.replace(
        "shape = \"point\"",
        "shape = \"cylinder\"\nradius = { value = 20, unit = \"mm\", source = \"sheet\" }\nlength = { value = 0.1, unit = \"m\", source = \"sheet\" }",
    );
    let loaded = load(&with_parts(&parts).expect("edits")).expect("loads");
    assert!((loaded.airframe.mass.mass_kg() - 1.5).abs() < 1e-15);
}

#[test]
fn mass_is_given_one_way_or_the_other() {
    let both = with_parts(PARTS).and_then(|text| {
        let at = text.find("[[mass.components]]")?;
        Some(format!(
            "{}[mass]\nmass = {{ value = 1.5, unit = \"kg\", source = \"sheet\" }}\n\n{}",
            &text[..at],
            &text[at..]
        ))
    });
    assert_eq!(
        refusal(both),
        Some(refused(
            "mass",
            "give either mass, cg and inertia, or components, not both"
        ))
    );
    let neither = with_parts("[mass]\n");
    assert_eq!(
        refusal(neither),
        Some(refused(
            "mass",
            "missing `mass`: give mass, cg and inertia, or [[mass.components]]"
        ))
    );
    let no_cg = edited(&[(
        "cg = { value = [0.0, 0.0, 0.01], unit = \"m\", source = \"sheet\" }\n",
        "",
    )]);
    assert_eq!(
        refusal(no_cg).map(|r| r.1).as_deref(),
        Some("missing `cg`: give mass, cg and inertia, or [[mass.components]]")
    );
}

// ---------------------------------------------------------------- rotors

const SECOND_ROTOR: &str = "
[[rotors]]
name = \"second\"
position = { value = [0.16, 0.16, -0.10], unit = \"m\", source = \"sheet\" }
axis = { value = [0, 0, -1], unit = \"1\", source = \"sheet\" }
spin = \"cw\"
propeller = \"p10\"
";

/// The valid fixture with a second rotor, `change` made to it.
fn with_second_rotor(from: &str, to: &str) -> Option<String> {
    let rotor = SECOND_ROTOR
        .contains(from)
        .then(|| SECOND_ROTOR.replacen(from, to, 1))?;
    let at = VALID.find("\n[propellers.p10]")?;
    Some(format!("{}{rotor}{}", &VALID[..at], &VALID[at..]))
}

#[test]
fn rotors_load_with_a_unit_axis_and_a_spin() {
    let text = edited(&[(
        "value = [0, 0, -1], unit = \"1\"",
        "value = [0, 0, -2], unit = \"1\"",
    )])
    .expect("edits");
    let loaded = load(&text).expect("loads");
    let rotor = &loaded.airframe.rotors[0];
    assert_eq!(rotor.axis, Vec3::new(0.0, 0.0, -1.0));
    assert_eq!(rotor.spin, Spin::Ccw);
    assert_eq!((Spin::Cw.name(), Spin::Ccw.name()), ("cw", "ccw"));
    assert_eq!(rotor.name, "front right");
    assert_eq!(rotor.propeller, "p10");
    assert_eq!((rotor.motor.as_deref(), rotor.esc.as_deref()), (None, None));
}

#[test]
fn stacked_rotors_pass_and_tilted_close_ones_are_refused() {
    let stacked = with_second_rotor("cw", "cw").expect("edits");
    assert_eq!(
        load(&stacked)
            .map(|loaded| loaded.airframe.rotors.len())
            .ok(),
        Some(2)
    );
    let barely = with_second_rotor("-0.10]", "-0.0311]").expect("edits");
    assert!(load(&barely).is_ok(), "planes 1.1 mm apart are stacked");
    let touching = with_second_rotor("-0.10]", "-0.0309]");
    assert_eq!(refusal(touching).map(|r| r.0), Some("rotors[1]".to_owned()));
    let tilted = with_second_rotor("[0, 0, -1]", "[0.1, 0, -1]");
    assert_eq!(
        refusal(tilted),
        Some(refused(
            "rotors[1]",
            "it is tilted to rotors[0] and their hubs are 0.07 m apart, less than the 0.254 m \
             their radii add up to: this version cannot verify their clearance"
        ))
    );
    let apart = with_second_rotor("[0.16, 0.16, -0.10]", "[-0.16, 0.16, -0.03]").expect("edits");
    assert!(load(&apart).is_ok(), "0.32 m apart clears 0.254 m");
    let exactly = with_second_rotor("[0.16, 0.16, -0.10]", "[0.16, -0.094, -0.03]").expect("edits");
    assert!(
        load(&exactly).is_ok(),
        "hubs exactly the radii apart just clear"
    );
}

#[test]
fn rotors_must_name_defined_parts_and_have_an_axis() {
    let cases = [
        (
            edited(&[("propeller = \"p10\"", "propeller = \"p11\"")]),
            "rotors[0].propeller",
            "no entry `p11` in [propellers]",
        ),
        (
            edited(&[("propeller = \"p10\"", "propeller = \"p10\"\nmotor = \"m1\"")]),
            "rotors[0].motor",
            "no entry `m1` in [motors]",
        ),
        (
            edited(&[("propeller = \"p10\"", "propeller = \"p10\"\nesc = \"e1\"")]),
            "rotors[0].esc",
            "no entry `e1` in [escs]",
        ),
        (
            edited(&[(
                "value = [0, 0, -1], unit = \"1\"",
                "value = [0, 0, 0], unit = \"1\"",
            )]),
            "rotors[0].axis.value",
            "must not be zero",
        ),
        (
            edited(&[("name = \"front right\"", "name = \"\"")]),
            "rotors[0].name",
            "must not be empty",
        ),
        (
            edited(&[("name = \"Example quadrotor\"", "name = \"  \"")]),
            "name",
            "must not be empty",
        ),
    ];
    for (text, path, reason) in cases {
        assert_eq!(refusal(text), Some(refused(path, reason)));
    }
    // Top-level keys come before the first table, so the empty list goes after the name.
    let no_rotors = VALID.find("[[rotors]]").and_then(|at| {
        let end = VALID.find("[propellers.p10]")?;
        let text = format!("{}{}", &VALID[..at], &VALID[end..]);
        let name = "name = \"Example quadrotor\"\n";
        text.contains(name)
            .then(|| text.replacen(name, &format!("{name}rotors = []\n"), 1))
    });
    assert_eq!(
        refusal(no_rotors),
        Some(refused("rotors", "an airframe needs at least one rotor"))
    );
}

#[test]
fn propellers_need_positive_sizes_and_thrust() {
    let cases = [
        (
            ("diameter = { value = 10,", "diameter = { value = 0,"),
            "propellers.p10.diameter.value",
            "must be positive; found 0",
        ),
        (
            ("max_thrust = { value = 2,", "max_thrust = { value = -2,"),
            "propellers.p10.max_thrust.value",
            "must be positive; found -2",
        ),
    ];
    for ((from, to), path, reason) in cases {
        assert_eq!(refusal(edited(&[(from, to)])), Some(refused(path, reason)));
    }
}

#[test]
fn thrust_to_weight_is_total_thrust_over_weight() {
    let loaded = load(VALID).expect("loads");
    assert!((thrust_to_weight(&loaded.airframe) - 2.0 / 1.5).abs() < 1e-15);
    let barely = edited(&[(
        "max_thrust = { value = 2, unit = \"kgf\"",
        "max_thrust = { value = 1.5, unit = \"kgf\"",
    )]);
    assert_eq!(
        refusal(barely).map(|r| r.0),
        Some("rotors".to_owned()),
        "a ratio of exactly 1 cannot climb"
    );
}

// ---------------------------------------------------------------- propulsion and the rest

/// The valid fixture with its rotor driven by motor `m`, whose table is `body`.
fn with_motor(body: &str) -> Option<String> {
    edited(&[("propeller = \"p10\"", "propeller = \"p10\"\nmotor = \"m\"")])
        .map(|text| format!("{text}\n[motors.m]\n{body}"))
}

const ELECTRICAL: &str = "kv = { value = 920, unit = \"rpm/V\", source = \"sheet\" }
resistance = { value = 0.1, unit = \"ohm\", source = \"sheet\" }
no_load_current = { value = 0.4, unit = \"A\", source = \"sheet\" }
";

const LAG: &str = "time_constant = { value = 30, unit = \"ms\", source = \"sheet\" }
max_speed = { value = 24000, unit = \"rpm\", source = \"sheet\" }
";

const MOTOR_INERTIA: &str = "inertia = { value = 200, unit = \"g cm^2\", source = \"sheet\" }\n";

#[test]
fn motors_are_electrical_or_a_time_constant_with_a_top_speed() {
    let electrical = with_motor(&format!("{ELECTRICAL}{MOTOR_INERTIA}")).expect("edits");
    let loaded = load(&electrical).expect("loads");
    let kv = loaded.airframe.motors["m"].kv_rad_s_v.expect("kv");
    assert!((kv - 920.0 * 2.0 * core::f64::consts::PI / 60.0).abs() < 1e-12);
    let lag = load(&with_motor(LAG).expect("edits")).expect("loads");
    assert_eq!(lag.airframe.motors["m"].time_constant_s, Some(0.03));
    let top = lag.airframe.motors["m"].max_speed_rad_s.expect("max speed");
    assert!((top - 24_000.0 * 2.0 * core::f64::consts::PI / 60.0).abs() < 1e-9);
    let cases = [
        (
            "kv = { value = 920, unit = \"rpm/V\", source = \"sheet\" }\n",
            "give kv, resistance and no_load_current together",
        ),
        (
            "mass = { value = 50, unit = \"g\", source = \"sheet\" }\n",
            "give kv, resistance and no_load_current, or time_constant with max_speed or \
             speed_map",
        ),
        (
            "time_constant = { value = 30, unit = \"ms\", source = \"sheet\" }\n",
            "give time_constant with max_speed or speed_map",
        ),
        (
            "max_speed = { value = 24000, unit = \"rpm\", source = \"sheet\" }\n",
            "give time_constant with max_speed or speed_map",
        ),
    ];
    for (body, reason) in cases {
        assert_eq!(
            refusal(with_motor(body)),
            Some(refused("motors.m", reason)),
            "{body}"
        );
    }
    assert_refused(
        with_motor(
            "time_constant = { value = 30, unit = \"ms\", source = \"sheet\" }\nmax_speed = { value = 400, unit = \"Hz\", source = \"sheet\" }\n",
        ),
        "motors.m.max_speed.unit",
        "`Hz` is not an angular rate; use a unit such as rpm or rad/s",
    );
}

/// A speed map's points, each `(duty, rpm)`.
type Points<'a> = &'a [(f64, f64)];

/// A lag motor with time constant 30 ms and a speed map of `points`, each `(duty, rpm)`.
fn with_speed_map(points: &[(f64, f64)]) -> Option<String> {
    let rows: Vec<String> = points
        .iter()
        .map(|(duty, rpm)| {
            format!(
                "[[motors.m.speed_map]]\n\
                 duty = {{ value = {duty}, unit = \"1\", source = \"sheet\" }}\n\
                 speed = {{ value = {rpm}, unit = \"rpm\", source = \"sheet\" }}\n"
            )
        })
        .collect();
    let time_constant = "time_constant = { value = 30, unit = \"ms\", source = \"sheet\" }\n";
    with_motor(&format!("{time_constant}{}", rows.concat()))
}

#[test]
fn a_speed_map_replaces_the_top_speed() {
    let text = with_speed_map(&[(0.0, 0.0), (0.5, 9000.0), (1.0, 15000.0)]).expect("edits");
    let loaded = load(&text).expect("loads");
    let motor = loaded.airframe.motors["m"];
    assert_eq!(motor.max_speed_rad_s, None);
    let rpm = 2.0 * core::f64::consts::PI / 60.0;
    let points: Vec<(f64, f64)> = motor.speed_map.expect("a map").points().collect();
    let expected = [(0.0, 0.0), (0.5, 9000.0 * rpm), (1.0, 15000.0 * rpm)];
    assert_eq!(points.len(), expected.len());
    for ((duty, speed), (want_duty, want_speed)) in points.into_iter().zip(expected) {
        assert_eq!(duty.to_bits(), f64::to_bits(want_duty));
        assert!((speed - want_speed).abs() < 1e-9, "{speed}");
    }
    let recorded = loaded
        .parameters
        .iter()
        .any(|record| record.path.to_string() == "motors.m.speed_map[2].speed");
    assert!(recorded, "the map's points are parameters");
}

#[test]
fn a_speed_map_goes_with_a_time_constant_and_not_with_a_top_speed() {
    let map = with_speed_map(&[(0.0, 0.0), (1.0, 15000.0)]).expect("edits");
    let both = map.replace(
        "time_constant = {",
        "max_speed = { value = 24000, unit = \"rpm\", source = \"sheet\" }\ntime_constant = {",
    );
    assert_eq!(
        refusal(Some(both)),
        Some(refused("motors.m", "give max_speed or speed_map, not both"))
    );
    let alone = map.replace(
        "time_constant = { value = 30, unit = \"ms\", source = \"sheet\" }\n",
        "",
    );
    assert_eq!(
        refusal(Some(alone)),
        Some(refused(
            "motors.m",
            "give time_constant with max_speed or speed_map"
        ))
    );
}

#[test]
fn a_speed_map_has_2_to_12_points() {
    let point = |index: u32| {
        let duty = f64::from(index) / 11.0;
        (duty, 100.0 * (duty + 0.01))
    };
    let most: Vec<(f64, f64)> = (0..12).map(point).collect();
    assert!(
        load(&with_speed_map(&most).expect("edits")).is_ok(),
        "12 points load"
    );
    let mut too_many = most.clone();
    too_many.insert(1, (0.001, 1.05));
    for (points, found) in [(too_many, 13), (vec![(0.0, 0.0)], 1)] {
        assert_eq!(
            refusal(with_speed_map(&points)),
            Some(refused(
                "motors.m.speed_map",
                &format!("a speed map needs 2 to 12 points; found {found}")
            ))
        );
    }
}

#[test]
fn a_speed_maps_duty_cycles_rise_from_0_to_1_and_its_speeds_rise() {
    let cases: [(Points<'_>, &str, &str); 7] = [
        (
            &[(0.1, 0.0), (1.0, 100.0)],
            "motors.m.speed_map[0].duty.value",
            "the first point's duty cycle is 0; found 0.1",
        ),
        (
            &[(0.0, 0.0), (0.9, 100.0)],
            "motors.m.speed_map[1].duty.value",
            "the last point's duty cycle is 1; found 0.9",
        ),
        (
            &[(0.0, 0.0), (0.5, 50.0), (0.5, 60.0), (1.0, 100.0)],
            "motors.m.speed_map[2].duty.value",
            "duty cycles rise strictly from 0 to 1; found 0.5 after 0.5",
        ),
        (
            &[(0.0, 0.0), (1.5, 50.0), (1.0, 100.0)],
            "motors.m.speed_map[1].duty.value",
            "duty cycles rise strictly from 0 to 1; found 1.5 after 0",
        ),
        (
            &[(0.0, -60.0), (1.0, 100.0)],
            "motors.m.speed_map[0].speed.value",
            "must be finite and not negative; found -6.283185307179586 rad/s",
        ),
        (
            &[(0.0, 0.0), (0.5, 60.0), (1.0, 60.0)],
            "motors.m.speed_map[2].speed.value",
            "speeds rise strictly; found 6.283185307179586 rad/s after 6.283185307179586 rad/s",
        ),
        (
            &[(0.0, 0.0), (0.5, 0.0), (1.0, 60.0)],
            "motors.m.speed_map[1].speed.value",
            "speeds rise strictly; found 0 rad/s after 0 rad/s",
        ),
    ];
    for (points, path, reason) in cases {
        assert_eq!(
            refusal(with_speed_map(points)),
            Some(refused(path, reason)),
            "{points:?}"
        );
    }
}

#[test]
fn a_speed_maps_points_have_a_duty_cycle_and_an_angular_rate() {
    let map = with_speed_map(&[(0.0, 0.0), (1.0, 15000.0)]).expect("edits");
    assert_refused(
        Some(map.replacen("unit = \"rpm\"", "unit = \"Hz\"", 1)),
        "motors.m.speed_map[0].speed.unit",
        "`Hz` is not an angular rate; use a unit such as rpm or rad/s",
    );
    assert_refused(
        Some(map.replace(
            "duty = { value = 0, unit = \"1\"",
            "duty = { value = 0, unit = \"ms\"",
        )),
        "motors.m.speed_map[0].duty.unit",
        "`ms` is not",
    );
    assert_refused(
        Some(map.replacen("duty = {", "duty_cycle = {", 1)),
        "motors.m.speed_map[0].duty_cycle",
        "unknown field `duty_cycle`, expected `duty` or `speed`",
    );
}

#[test]
fn an_electrical_motor_needs_the_inertia_it_turns() {
    assert_eq!(
        refusal(with_motor(ELECTRICAL)),
        Some(refused(
            "rotors[0]",
            "motor `m` is electrical, so it needs the inertia it turns: give the motor's inertia, \
             the propeller's, or both"
        ))
    );
    let propeller_only = with_motor(ELECTRICAL).and_then(|text| {
        let anchor = "max_thrust = { value = 2, unit = \"kgf\", source = \"sheet\" }";
        text.contains(anchor).then(|| {
            text.replacen(
                anchor,
                &format!(
                    "{anchor}\ninertia = {{ value = 645, unit = \"g cm^2\", source = \"sheet\" }}"
                ),
                1,
            )
        })
    });
    assert!(
        load(&propeller_only.expect("edits")).is_ok(),
        "the propeller's inertia is enough"
    );
    assert!(
        load(&with_motor(LAG).expect("edits")).is_ok(),
        "the lag tier needs no inertia"
    );
}

#[test]
fn escs_batteries_drag_controllers_and_visual_hints_load_in_si() {
    let loaded = load(EXAMPLE).expect("the example loads");
    let airframe = &loaded.airframe;
    let esc = airframe.escs["20a"];
    assert_eq!((esc.latency_s, esc.braking), (Some(0.002), Braking::Active));
    let battery = airframe.battery.as_ref().expect("a battery");
    assert_eq!(battery.cells, 3);
    assert!((battery.capacity_a_s - 10_800.0).abs() < 1e-9);
    assert_eq!(battery.cell_resistance_ohm, Some(0.01));
    assert_eq!(battery.rc, Some((0.008, 2500.0)));
    assert_eq!(battery.cutoff_voltage_v, Some(3.3));
    assert_eq!(battery.ocv.len(), 12);
    assert_eq!(battery.ocv.first(), Some(&(0.0, 3.27)));
    assert_eq!(battery.ocv.last(), Some(&(1.0, 4.2)));
    let drag = airframe.drag.expect("drag");
    assert!((drag.area_m2[2] - 0.03).abs() < 1e-15);
    let controller = airframe.controller.as_ref().expect("a controller");
    assert_eq!(controller.kind, "cascaded-pid");
    assert!((controller.gains["attitude_p"] - 11.0).abs() < 1e-15);
    let visual = airframe.visual.as_ref().expect("visual hints");
    assert_eq!(visual.color.as_deref(), Some("#2f6fde"));
    assert_eq!(visual.body_size_m, Some([0.12, 0.12, 0.04]));
    assert_eq!(visual.arm_width_m, Some(0.02));
    assert_eq!(visual.frame_material, Some(FrameMaterial::Plastic));
    let near = |found: f64, expected: f64| (found - expected).abs() < 1e-15;
    assert!(visual.motor_diameter_m.is_some_and(|m| near(m, 0.028)));
    assert!(visual.motor_height_m.is_some_and(|m| near(m, 0.026)));
    let pack = visual.battery.expect("a battery to draw");
    let found = [pack.center_m.to_array(), pack.size_m].concat();
    let expected = [0.0, 0.0, 0.035, 0.14, 0.045, 0.035];
    assert!(found.iter().zip(expected).all(|(m, want)| near(*m, want)));
    let (gear, height_m) = visual.landing_gear.expect("landing gear");
    assert!(gear == LandingGear::Skids && near(height_m, 0.12));
    assert_eq!(loaded.warnings, vec![]);
}

#[test]
fn bad_values_in_the_other_tables_are_refused() {
    let cases = [
        (
            "[drag]\narea = { value = [0.01, -0.01, 0.03], unit = \"m^2\", source = \"sheet\" }\n",
            "drag.area.value[1]",
            "must not be negative",
        ),
        (
            "[controller]\nkind = \"\"\n",
            "controller.kind",
            "must not be empty",
        ),
        (
            "[controller]\nkind = \"pid\"\ngains.p = { value = 1, unit = \"furlong\", source = \"sheet\" }\n",
            "controller.gains.p.unit",
            "unknown unit `furlong`",
        ),
        (
            "[battery]\ncells = { value = 3, unit = \"1\", source = \"sheet\" }\ncapacity = { value = 3000, unit = \"mA\", source = \"sheet\" }\n",
            "battery.capacity.unit",
            "`mA` is not a charge; use a unit such as mAh or Ah",
        ),
        (
            "[escs.e]\nbraking = \"sometimes\"\n",
            "escs.e.braking",
            "unknown variant `sometimes`",
        ),
    ];
    for (extra, path, reason) in cases {
        let (found_path, found_reason) = refusal(Some(extended(extra))).expect(path);
        assert_eq!(found_path, path);
        assert!(found_reason.contains(reason), "{found_reason}");
    }
}

/// The valid file with a `[collision]` table whose only part is `part`.
fn colliding(friction: f64, part: &str) -> String {
    let own = |value: &str, unit: &str| {
        format!("{{ value = {value}, unit = \"{unit}\", source = \"sheet\" }}")
    };
    let part = part
        .replace("MM", &own("[1, 2, 3]", "mm"))
        .replace("DEG", &own("[0, 90, 0]", "deg"))
        .replace("CM", &own("4", "cm"))
        .replace("SPRING", &own("2", "N/mm"))
        .replace("DAMPER", &own("30", "N s/m"))
        .replace("ZERO", &own("0", "cm"));
    let valid = VALID.replacen("schema_version = 1", "schema_version = 2", 1);
    format!(
        "{valid}\n[collision]\nfriction = {}\nrestitution = {}\n[[collision.parts]]\n{part}",
        own(&format!("{friction:?}"), "1"),
        own("0.1", "1"),
    )
}

#[test]
fn collision_shapes_load_in_si() {
    let part = "name = \"skid\"\nshape = \"capsule\"\nposition = MM\norientation = DEG\n\
                radius = CM\nlength = CM\n";
    let airframe = load(&colliding(0.5, part)).expect("it loads").airframe;
    let collision = airframe.collision.expect("a [collision] table");
    let near = |found: f64, expected: f64| (found - expected).abs() < 1e-15;
    assert!(near(collision.material.friction, 0.5) && near(collision.material.restitution, 0.1));
    let [skid] = collision.parts.as_slice() else {
        panic!("one part: {:?}", collision.parts);
    };
    assert_eq!(skid.name, "skid");
    assert!(near(skid.fixture.position_m.y, 0.002));
    let rod = Shape::capsule(0.02, 0.04).expect("a capsule");
    assert_eq!(skid.fixture.shape, rod);
    let forward = skid.fixture.q_bp.rotate(Vec3::new(0.0, 0.0, 1.0));
    assert!(near(forward.x, 1.0), "{forward:?}");
}

#[test]
fn bad_collision_shapes_are_refused() {
    let ball = "name = \"ball\"\nshape = \"sphere\"\nposition = MM\n";
    let whole = format!("{ball}radius = CM\n");
    let part = "collision.parts[0]";
    let cases = [
        (
            0.5,
            ball.to_owned(),
            format!("{part}.radius"),
            "a sphere needs a radius",
        ),
        (
            0.5,
            format!("{whole}size = MM\n"),
            format!("{part}.size"),
            "a sphere has no size",
        ),
        (
            0.5,
            format!("{ball}radius = ZERO\n"),
            part.to_owned(),
            "positive",
        ),
        (
            0.5,
            whole.replace("\"ball\"", "\" \""),
            format!("{part}.name"),
            "must not be empty",
        ),
        (
            5.5,
            whole.clone(),
            "collision.friction.value".to_owned(),
            "must be from 0 to 5; found 5.5",
        ),
        (
            -0.1,
            whole,
            "collision.friction.value".to_owned(),
            "must be from 0 to 5; found -0.1",
        ),
    ];
    for (friction, shape, path, reason) in cases {
        let (at, said) = refusal(Some(colliding(friction, &shape))).expect("a refusal");
        assert_eq!(at, path, "{said}");
        assert!(said.contains(reason), "{said}");
    }
}

/// A part gives way if it has both a stiffness and a damping, both positive.
#[test]
fn collision_parts_can_be_springy() {
    let ball = "name = \"foot\"\nshape = \"sphere\"\nposition = MM\nradius = CM\n";
    let with = |extra: &str| colliding(0.5, &format!("{ball}{extra}"));
    let spring = |text: String| {
        let collision = load(&text).expect("it loads").airframe.collision;
        collision.and_then(|own| own.parts.first().and_then(|part| part.spring))
    };
    assert_eq!(spring(with("")), None);
    let given = Spring {
        stiffness_n_m: 2000.0,
        damping_n_s_m: 30.0,
    };
    let both = "stiffness = SPRING\ndamping = DAMPER\n";
    assert_eq!(spring(with(both)), Some(given));
    for (extra, field, reason) in [
        (
            "stiffness = SPRING\n",
            "damping",
            "missing beside `stiffness`",
        ),
        (
            "damping = DAMPER\n",
            "stiffness",
            "missing beside `damping`",
        ),
        (
            "stiffness = { value = 0, unit = \"N/m\", source = \"sheet\" }\ndamping = DAMPER\n",
            "stiffness.value",
            "must be positive",
        ),
        (
            "stiffness = SPRING\ndamping = { value = -1, unit = \"N s/m\", source = \"sheet\" }\n",
            "damping.value",
            "must be positive",
        ),
        (
            "stiffness = CM\ndamping = DAMPER\n",
            "stiffness.unit",
            "a stiffness",
        ),
    ] {
        let (at, said) = refusal(Some(with(extra))).expect("a refusal");
        assert_eq!(at, format!("collision.parts[0].{field}"), "{said}");
        assert!(said.contains(reason), "{said}");
    }
}

#[test]
fn a_collision_table_needs_version_2_and_parts() {
    let empty = colliding(0.5, "").replace("[[collision.parts]]\n", "parts = []\n");
    let old = empty.replacen("schema_version = 2", "schema_version = 1", 1);
    let refused_at = |text: String| refusal(Some(text)).map(|(path, _)| path);
    assert_eq!(refused_at(old).as_deref(), Some("collision"));
    assert_eq!(refused_at(empty).as_deref(), Some("collision.parts"));
}

#[test]
fn bad_colors_and_materials_are_refused() {
    let cases = [
        (
            "[visual]\ncolor = \"blue\"\n",
            "visual.color",
            "a color is # and six hexadecimal digits; found \"blue\"",
        ),
        (
            "[visual]\ncolor = \"#12345g\"\n",
            "visual.color",
            "a color is # and six hexadecimal digits",
        ),
        (
            "[visual]\nframe_material = \"wood\"\n",
            "visual.frame_material",
            "unknown variant `wood`",
        ),
        (
            "[visual]\nmodel = \"body.gltf\"\n",
            "visual.model",
            "a model is the name of a .glb file in airframes/models",
        ),
        (
            "[visual]\nmodel = \"../body.glb\"\n",
            "visual.model",
            "a model is the name of a .glb file in airframes/models",
        ),
        (
            "[visual]\nmodel = \"https://example.org/body.glb\"\n",
            "visual.model",
            "a model is the name of a .glb file in airframes/models",
        ),
        (
            "[visual]\nmodel = \".glb\"\n",
            "visual.model",
            "a model is the name of a .glb file in airframes/models",
        ),
        (
            "[visual]\nmodel = \".hidden.glb\"\n",
            "visual.model",
            "a model is the name of a .glb file in airframes/models",
        ),
    ];
    for (extra, path, reason) in cases {
        let (found_path, found_reason) = refusal(Some(extended(extra))).expect(path);
        assert_eq!(found_path, path);
        assert!(found_reason.contains(reason), "{found_reason}");
    }
}

#[test]
fn bad_sizes_and_halves_of_a_pair_are_refused() {
    let cases = [
        (
            "[visual]\nbody_size = { value = [0.1, 0, 0.1], unit = \"m\", source = \"sheet\" }\n",
            "visual.body_size.value[1]",
            "must be positive",
        ),
        (
            "[visual]\nbattery_size = { value = [0.1, 0.1, -0.1], unit = \"m\", source = \"sheet\" }\nbattery_position = { value = [0, 0, 0], unit = \"m\", source = \"sheet\" }\n",
            "visual.battery_size.value[2]",
            "must be positive",
        ),
        (
            "[visual]\nbattery_size = { value = [0.1, 0.1, 0.1], unit = \"m\", source = \"sheet\" }\n",
            "visual.battery_size",
            "needs `battery_position` too",
        ),
        (
            "[visual]\nbattery_position = { value = [0, 0, 0], unit = \"m\", source = \"sheet\" }\n",
            "visual.battery_position",
            "needs `battery_size` too",
        ),
        (
            "[visual]\nlanding_gear = \"skids\"\n",
            "visual.landing_gear",
            "needs `landing_gear_height` too",
        ),
        (
            "[visual]\nlanding_gear_height = { value = 0.1, unit = \"m\", source = \"sheet\" }\n",
            "visual.landing_gear_height",
            "needs `landing_gear` too",
        ),
        (
            "[visual]\nlanding_gear = \"feet\"\nlanding_gear_height = { value = 0, unit = \"m\", source = \"sheet\" }\n",
            "visual.landing_gear_height.value",
            "must be positive",
        ),
        (
            "[visual]\nmotor_height = { value = -1, unit = \"mm\", source = \"sheet\" }\n",
            "visual.motor_height.value",
            "must be positive",
        ),
    ];
    for (extra, path, reason) in cases {
        let (found_path, found_reason) = refusal(Some(extended(extra))).expect(path);
        assert_eq!(found_path, path);
        assert!(found_reason.contains(reason), "{found_reason}");
    }
}

#[test]
fn bad_battery_tables_are_refused() {
    let cases = [
        (
            "[battery]\ncells = { value = 3, unit = \"1\", source = \"sheet\" }\ncapacity = { value = 3000, unit = \"mAh\", source = \"sheet\" }\ninternal_resistance = { value = 30, unit = \"mohm\", source = \"sheet\" }\n",
            "battery.internal_resistance",
            "unknown field `internal_resistance`",
        ),
        (
            "[battery]\ncells = { value = 3, unit = \"1\", source = \"sheet\" }\ncapacity = { value = 3000, unit = \"mAh\", source = \"sheet\" }\nocv = []\n",
            "battery.ocv",
            "needs 2 to 32 points; found 0",
        ),
        (
            "[battery]\ncells = { value = 3, unit = \"1\", source = \"sheet\" }\ncapacity = { value = 3000, unit = \"mAh\", source = \"sheet\" }\nrc_resistance = { value = 8, unit = \"mohm\", source = \"sheet\" }\nocv = [{ soc = { value = 0, unit = \"1\", source = \"sheet\" }, voltage = { value = 3.5, unit = \"V\", source = \"sheet\" } }, { soc = { value = 1, unit = \"1\", source = \"sheet\" }, voltage = { value = 4.2, unit = \"V\", source = \"sheet\" } }]\n",
            "battery",
            "give rc_resistance and rc_capacitance together",
        ),
        (
            "[battery]\ncells = { value = 3, unit = \"1\", source = \"sheet\" }\ncapacity = { value = 3000, unit = \"mAh\", source = \"sheet\" }\nocv = [{ soc = { value = 0.5, unit = \"1\", source = \"sheet\" }, voltage = { value = 3.5, unit = \"V\", source = \"sheet\" } }, { soc = { value = 0.5, unit = \"1\", source = \"sheet\" }, voltage = { value = 4.2, unit = \"V\", source = \"sheet\" } }]\n",
            "battery.ocv[1].soc.value",
            "states of charge rise strictly from 0 to 1; found 0.5 after 0.5",
        ),
        (
            "[battery]\ncells = { value = 3, unit = \"1\", source = \"sheet\" }\ncapacity = { value = 3000, unit = \"mAh\", source = \"sheet\" }\nocv = [{ soc = { value = 0, unit = \"1\", source = \"sheet\" }, voltage = { value = 3.5, unit = \"mA\", source = \"sheet\" } }, { soc = { value = 1, unit = \"1\", source = \"sheet\" }, voltage = { value = 4.2, unit = \"V\", source = \"sheet\" } }]\n",
            "battery.ocv[0].voltage.unit",
            "`mA` is not a voltage; use a unit such as V or mV",
        ),
    ];
    for (extra, path, reason) in cases {
        let (found_path, found_reason) = refusal(Some(extended(extra))).expect(path);
        assert_eq!(found_path, path);
        assert!(found_reason.contains(reason), "{found_reason}");
    }
}

#[test]
fn parts_no_rotor_uses_are_reported() {
    let text = extended(
        "\n[propellers.spare]\ndiameter = { value = 5, unit = \"in\", source = \"sheet\" }\nblades = { value = 3, unit = \"1\", source = \"sheet\" }\nmax_thrust = { value = 1, unit = \"N\", source = \"sheet\" }\n\n[motors.spare]\ntime_constant = { value = 0.02, unit = \"s\", source = \"sheet\" }\nmax_speed = { value = 2000, unit = \"rad/s\", source = \"sheet\" }\n\n[escs.spare]\nbraking = \"none\"\n",
    );
    let loaded = load(&text).expect("loads");
    let warnings: Vec<String> = loaded.warnings.iter().map(ToString::to_string).collect();
    assert_eq!(
        warnings,
        [
            "propellers.spare: no rotor uses it",
            "motors.spare: no rotor uses it",
            "escs.spare: no rotor uses it",
        ]
    );
    assert_eq!(loaded.airframe.escs["spare"].braking, Braking::None);
}

// ---------------------------------------------------------------- the generated page

#[test]
fn the_published_page_matches_the_example_airframe() {
    let loaded = load_airframe("airframes/example-quadrotor.toml", EXAMPLE).expect("loads");
    assert_eq!(airframe_page(&loaded), EXAMPLE_PAGE);
}

#[test]
fn the_page_lists_every_parameter_with_its_source() {
    let loaded = load(EXAMPLE).expect("loads");
    let page = airframe_page(&loaded);
    assert_eq!(loaded.parameters.len(), 104 + 3 * 18 + 1 + 24 + 9);
    for record in &loaded.parameters {
        let row = format!(
            "| `{}` | {} | `{}` | {} |",
            record.path, record.value, record.unit, record.si
        );
        assert!(page.contains(&row), "{row}");
    }
    for record in &loaded.parameters {
        let measured = record
            .path
            .to_string()
            .starts_with("propellers.\"10x4.7\".blade")
            || ["diameter", "pitch", "blades"]
                .iter()
                .any(|field| record.path.to_string() == format!("propellers.\"10x4.7\".{field}"));
        let expected = if measured {
            "uiuc-geometry"
        } else {
            "illustrative"
        };
        assert_eq!(record.source.as_deref(), Some(expected), "{}", record.path);
    }
    assert!(page.contains("| `10x4.7` | 0.254 m | 2 | `bemt` (tier 2) | `e63`, 18 stations | — |"));
    assert!(page.contains("| 2 | front left | [0.1591, -0.1591, -0.035] m | [0, 0, -1] | cw | `10x4.7` | `2212-920` | `20a` |"));
    assert!(page.contains("| 7 | front right motor and propeller | cylinder |"));
    assert!(!page.contains("## Warnings"));
}

#[test]
fn the_page_shows_missing_sources_and_warnings() {
    let text = include_str!("fixtures/airframe/missing_source.toml");
    let page = airframe_page(&load(text).expect("loads"));
    assert!(
        page.contains("| `mass.mass` | 1.5 | `kg` | 1.5 kg | — | **none** |"),
        "{page}"
    );
    assert!(
        page.ends_with("\n## Warnings\n\n- `mass.mass`: no source\n"),
        "{page}"
    );
    assert!(
        !page.contains("## Parts"),
        "a direct mass table has no parts"
    );
    assert!(page.contains(
        "| 0 | front right | [0.16, 0.16, -0.03] m | [0, 0, -1] | ccw | `p10` | — | — |"
    ));
}

#[test]
fn table_cells_escape_pipes() {
    let text = edited(&[("name = \"front right\"", "name = \"left | right\"")]).expect("edits");
    let page = airframe_page(&load(&text).expect("loads"));
    assert!(page.contains("| left \\| right |"), "{page}");
}

// ---------------------------------------------------------------- boundaries found by mutation testing

#[test]
fn powers_and_derived_symbols_have_the_right_dimensions() {
    let powered = parse_unit("kg^2 s^-2 A^3 rad^2").map(|unit| unit.dimension);
    assert_eq!(powered, Ok(Dimension([0, 2, -2, 3, 2])));
    let derived = [
        ("Hz", "1/s"),
        ("N", "kg m/s^2"),
        ("J", "N m"),
        ("W", "J/s"),
        ("V", "W/A"),
        ("mV", "W/A"),
        ("ohm", "V/A"),
        ("Ah", "A s"),
        ("F", "A s/V"),
        ("rpm", "rad/s"),
    ];
    for (symbol, definition) in derived {
        assert_eq!(
            parse_unit(symbol).map(|unit| unit.dimension),
            parse_unit(definition).map(|unit| unit.dimension),
            "{symbol}"
        );
    }
}

#[test]
fn a_value_that_is_not_a_table_or_a_number_is_refused() {
    assert_refused(
        edited(&[(
            "mass = { value = 1.5, unit = \"kg\", source = \"sheet\" }",
            "mass = \"heavy\"",
        )]),
        "mass.mass",
        "expected a table { value, unit, source, uncertainty }",
    );
}

#[test]
fn a_matrix_uncertainty_is_checked_entry_by_entry() {
    assert_refused(
        edited(&[(
            "unit = \"kg m^2\"",
            "unit = \"kg m^2\"\nuncertainty = [[0, 0, 0], [0, 0, -1e-4], [0, 0, 0]]",
        )]),
        "mass.inertia.uncertainty[1][2]",
        "an uncertainty must be finite and not negative; found -0.0001",
    );
}

#[test]
fn the_page_shows_a_matrix_as_rows() {
    let page = airframe_page(&load(VALID).expect("loads"));
    let row = "| `mass.inertia` | [[0.029, 0, 0.0004], [0, 0.03, 0], [0.0004, 0, 0.055]] | `kg m^2` \
               | [[0.029, 0, 0.0004], [0, 0.03, 0], [0.0004, 0, 0.055]] kg·m² | — | `sheet` |";
    assert!(page.contains(row), "{page}");
}

#[test]
fn a_zero_drag_area_is_allowed() {
    let text =
        extended("[drag]\narea = { value = [0, 0, 0.03], unit = \"m^2\", source = \"sheet\" }\n");
    let loaded = load(&text).expect("loads");
    assert_eq!(loaded.airframe.drag.map(|drag| drag.area_m2[0]), Some(0.0));
}

#[test]
fn the_center_of_pressure_is_optional_and_a_length() {
    let area = "[drag]\narea = { value = [0, 0, 0.03], unit = \"m^2\", source = \"sheet\" }\n";
    let without = load(&extended(area)).expect("loads").airframe.drag;
    let center = without.and_then(|drag| drag.center_of_pressure_m);
    assert_eq!(center, None, "left out, it acts at the center of mass");
    let with = |point: &str| {
        extended(&format!(
            "{area}center_of_pressure = {{ value = [5, 0, -20], unit = \"{point}\", \
             source = \"sheet\" }}\n"
        ))
    };
    let drag = load(&with("mm"))
        .expect("loads")
        .airframe
        .drag
        .expect("drag");
    let point = drag
        .center_of_pressure_m
        .expect("a center of pressure")
        .to_array();
    assert_eq!(
        point.map(f64::to_bits),
        [0.005, 0.0, -0.02].map(f64::to_bits)
    );
    let refused = match load(&with("m^2")) {
        Err(EngineError::Config { path, reason, .. }) => (path.to_string(), reason),
        other => (format!("{other:?}"), String::new()),
    };
    assert_eq!(
        refused,
        (
            "drag.center_of_pressure.unit".to_owned(),
            "`m^2` is not a length; use a unit such as m, mm or in".to_owned()
        )
    );
}

#[test]
fn every_pair_of_rotors_is_checked() {
    let third = "
[[rotors]]
name = \"rear right\"
position = { value = [-0.16, 0.16, -0.03], unit = \"m\", source = \"sheet\" }
axis = { value = [0, 0, -1], unit = \"1\", source = \"sheet\" }
spin = \"cw\"
propeller = \"p10\"

[[rotors]]
name = \"rear left\"
position = { value = [-0.16, -0.05, -0.03], unit = \"m\", source = \"sheet\" }
axis = { value = [0, 0, -1], unit = \"1\", source = \"sheet\" }
spin = \"ccw\"
propeller = \"p10\"
";
    let text = VALID
        .find("\n[propellers.p10]")
        .map(|at| format!("{}{third}{}", &VALID[..at], &VALID[at..]));
    assert_refused(text, "rotors[2]", "its disk overlaps rotors[1]'s");
}

#[test]
fn disk_planes_exactly_1_mm_apart_are_one_plane() {
    // Hubs at z = 0 and z = -0.001 m: the planes are COPLANAR_M apart to the bit.
    let text = with_second_rotor("[0.16, 0.16, -0.10]", "[0.16, 0.16, -0.001]").and_then(|text| {
        let first = "[0.16, 0.16, -0.03], unit = \"m\"";
        text.contains(first)
            .then(|| text.replacen(first, "[0.16, 0.16, 0], unit = \"m\"", 1))
    });
    assert_refused(text, "rotors[1]", "its disk overlaps rotors[0]'s");
}

#[test]
fn the_cascades_gains_load_in_si_whatever_their_units() {
    let text = extended(
        "[controller]\nkind = \"cascaded-pid\"\n\
         gains.roll_rate_i = { value = 150, unit = \"1/s^2\", source = \"sheet\" }\n\
         gains.rate_d_cutoff = { value = 30, unit = \"Hz\", source = \"sheet\" }\n\
         gains.max_tilt = { value = 30, unit = \"deg\", source = \"sheet\" }\n\
         gains.max_yaw_rate = { value = 60, unit = \"rpm\", source = \"sheet\" }\n\
         gains.max_speed = { value = 36, unit = \"km/h\", source = \"sheet\" }\n\
         gains.roll_rate_d = { value = 4.8, unit = \"1\", source = \"sheet\" }\n\
         gains.velocity_d = { value = 0, unit = \"1\", source = \"sheet\" }\n",
    );
    let loaded = load(&text).expect("the gains load");
    let gains = &loaded
        .airframe
        .controller
        .as_ref()
        .expect("a controller")
        .gains;
    let close = |name: &str, wanted: f64| (gains[name] - wanted).abs() < 1e-12 * wanted;
    assert!(close("roll_rate_i", 150.0) && close("rate_d_cutoff", 30.0));
    assert!(close("max_tilt", core::f64::consts::FRAC_PI_6));
    assert!(close("max_yaw_rate", 2.0 * core::f64::consts::PI));
    assert!(close("max_speed", 10.0) && close("roll_rate_d", 4.8));
    assert!(
        gains["velocity_d"].abs() < 1e-300,
        "a gain of zero is allowed"
    );
}

#[test]
fn gains_the_cascade_cannot_use_are_refused() {
    let cases = [
        (
            "[controller]\nkind = \"cascaded-pid\"\ngains.attitude_d = { value = 1, unit = \"1\", source = \"sheet\" }\n",
            "controller.gains.attitude_d",
            "is not a gain of the cascaded controller; it has roll_rate_p, roll_rate_i",
        ),
        (
            "[controller]\nkind = \"cascaded-pid\"\ngains.roll_rate_i = { value = 1, unit = \"1/s\", source = \"sheet\" }\n",
            "controller.gains.roll_rate_i.unit",
            "a rate per second",
        ),
        (
            "[controller]\nkind = \"cascaded-pid\"\ngains.attitude_p = { value = -1, unit = \"1/s\", source = \"sheet\" }\n",
            "controller.gains.attitude_p.value",
            "must not be negative",
        ),
    ];
    for (extra, path, reason) in cases {
        let (found_path, found_reason) = refusal(Some(extended(extra))).expect(path);
        assert_eq!(found_path, path);
        assert!(found_reason.contains(reason), "{found_reason}");
    }
}

#[test]
fn the_geometric_controllers_gains_load_in_si_and_others_are_refused() {
    let text = extended(
        "[controller]\nkind = \"geometric-se3\"\n\
         gains.position_k = { value = 4, unit = \"1/s^2\", source = \"sheet\" }\n\
         gains.velocity_k = { value = 3, unit = \"1/s\", source = \"sheet\" }\n\
         gains.max_tilt = { value = 30, unit = \"deg\", source = \"sheet\" }\n",
    );
    let loaded = load(&text).expect("the gains load");
    let controller = loaded.airframe.controller.as_ref().expect("a controller");
    assert_eq!(controller.kind, "geometric-se3");
    let close = |name: &str, wanted: f64| (controller.gains[name] - wanted).abs() < 1e-12 * wanted;
    assert!(close("position_k", 4.0) && close("velocity_k", 3.0));
    assert!(close("max_tilt", core::f64::consts::FRAC_PI_6));
    let cases = [
        (
            "[controller]\nkind = \"geometric-se3\"\ngains.attitude_p = { value = 1, unit = \"1/s\", source = \"sheet\" }\n",
            "controller.gains.attitude_p",
            "is not a gain of the geometric controller; it has position_k, velocity_k, attitude_k, rate_k, max_tilt, max_rate",
        ),
        (
            "[controller]\nkind = \"geometric-se3\"\ngains.attitude_k = { value = 1, unit = \"1/s\", source = \"sheet\" }\n",
            "controller.gains.attitude_k.unit",
            "a rate per second",
        ),
        (
            "[controller]\nkind = \"geometric-se3\"\ngains.rate_k = { value = -1, unit = \"1/s\", source = \"sheet\" }\n",
            "controller.gains.rate_k.value",
            "must not be negative",
        ),
    ];
    for (extra, path, reason) in cases {
        let (found_path, found_reason) = refusal(Some(extended(extra))).expect(path);
        assert_eq!(found_path, path);
        assert!(found_reason.contains(reason), "{found_reason}");
    }
}
