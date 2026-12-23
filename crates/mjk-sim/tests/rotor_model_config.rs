//! Rotor models in the airframe format (#23): the example airframe's 10×4.7 is the UIUC
//! propeller of the validation study, a run can choose any tier, tiers 0 and 1 are generated at
//! hover unless written, and every missing or refused field is named.

use core::f64::consts::PI;

use mjk_aero::rotor::{RotorError, RotorModel, RotorTier};
use mjk_core::EngineError;
use mjk_sim::config::{
    GENERATED_TABLE_POINTS, InflowKind, LoadedAirframe, RotorChoice, RotorModelError,
    airframe_page, bladed_propeller, hover_calibration, hover_thrust_n, inflow_profile,
    load_airframe, rotor_model, sea_level,
};
use mjk_sim::validation::propeller::{propeller, uiuc};

const VALID: &str = include_str!("fixtures/airframe/valid.toml");
const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const P10: &str = "max_thrust = { value = 2, unit = \"kgf\", source = \"sheet\" }";

fn load(text: &str) -> Result<LoadedAirframe, EngineError> {
    load_airframe("test.toml", text)
}

/// The valid fixture with `fields` added to its propeller and `tables` appended.
fn with_propeller(fields: &str, tables: &str) -> String {
    format!(
        "{}{tables}",
        VALID.replacen(P10, &format!("{P10}\n{fields}"), 1)
    )
}

/// The field and reason a document is refused with.
fn refusal(text: &str) -> (String, String) {
    match load(text) {
        Err(EngineError::Config { path, reason, .. }) => (path.to_string(), reason),
        other => (format!("{other:?}"), String::new()),
    }
}

const BLADE: &str = "
[propellers.p10.blade]
airfoil = \"e63\"

[[propellers.p10.blade.stations]]
radius_ratio = { value = 0.15, unit = \"1\", source = \"sheet\" }
chord_ratio = { value = 0.11, unit = \"1\", source = \"sheet\" }
twist = { value = 21, unit = \"deg\", source = \"sheet\" }

[[propellers.p10.blade.stations]]
radius_ratio = { value = 1, unit = \"1\", source = \"sheet\" }
chord_ratio = { value = 0.04, unit = \"1\", source = \"sheet\" }
twist = { value = 5, unit = \"deg\", source = \"sheet\" }
";

const TABLE: &str = "
[[propellers.p10.table]]
advance_ratio = { value = 0, unit = \"1\", source = \"sheet\" }
thrust_coefficient = { value = 0.11, unit = \"1\", source = \"sheet\" }
power_coefficient = { value = 0.045, unit = \"1\", source = \"sheet\" }

[[propellers.p10.table]]
advance_ratio = { value = 0.6, unit = \"1\", source = \"sheet\" }
thrust_coefficient = { value = 0.01, unit = \"1\", source = \"sheet\" }
power_coefficient = { value = 0.02, unit = \"1\", source = \"sheet\" }
";

const COEFFICIENTS: &str = "
[propellers.p10.coefficients]
thrust = { value = 1.6e-5, unit = \"N s^2/rad^2\", source = \"sheet\" }
torque = { value = 2.5e-7, unit = \"N m s^2/rad^2\", source = \"sheet\" }
";

#[test]
fn the_example_propeller_is_the_uiuc_10x4_7() {
    let loaded = load(EXAMPLE).unwrap();
    let propeller_10 = &loaded.airframe.propellers["10x4.7"];
    let blade = propeller_10.model.blade.as_ref().unwrap();
    assert_eq!(blade.airfoil, "e63");
    assert_eq!(blade.stations.len(), uiuc::GEOMETRY.len());
    for (station, (radius, chord, twist_deg)) in blade.stations.iter().zip(uiuc::GEOMETRY) {
        assert_eq!(station.radius_ratio.to_bits(), radius.to_bits());
        assert_eq!(station.chord_ratio.to_bits(), chord.to_bits());
        assert!((station.twist_rad - twist_deg * PI / 180.0).abs() < 1e-15);
    }
    assert!((propeller_10.diameter_m - uiuc::DIAMETER_M).abs() < 1e-15);
    assert_eq!(propeller_10.blades, uiuc::BLADES);
    let bladed = bladed_propeller(propeller_10).unwrap().unwrap();
    let study = propeller().unwrap();
    let air = sea_level();
    for climb in [0.0, 4.0] {
        let ours = bladed.solve(500.0, climb, &air).unwrap();
        let theirs = study.solve(500.0, climb, &air).unwrap();
        assert!(
            (ours.thrust_n / theirs.thrust_n - 1.0).abs() < 1e-9,
            "{climb}"
        );
        assert!(
            (ours.torque_n_m / theirs.torque_n_m - 1.0).abs() < 1e-9,
            "{climb}"
        );
    }
}

#[test]
fn a_run_chooses_any_tier_of_the_example() {
    let loaded = load(EXAMPLE).unwrap();
    let airframe = &loaded.airframe;
    let rotor = &airframe.rotors[0];
    let named = rotor_model(airframe, rotor, None).unwrap().unwrap();
    assert_eq!(named.tier(), RotorTier::Bemt);
    let calibration = hover_calibration(airframe, rotor).unwrap().unwrap();
    let hover = hover_thrust_n(airframe);
    assert!((hover - 1.108 * 9.806_65 / 4.0).abs() < 1e-12);
    let wind = mjk_aero::rotor::RelativeWind {
        axial_m_s: 0.0,
        edgewise_m_s: 0.0,
    };
    for tier in RotorTier::ALL {
        let model = rotor_model(airframe, rotor, Some(tier)).unwrap().unwrap();
        assert_eq!(model.tier(), tier);
        let loads = model
            .loads(
                calibration.speed_rad_s,
                wind,
                rotor.spin.sense(),
                &sea_level(),
            )
            .unwrap();
        assert!((loads.thrust_n / hover - 1.0).abs() < 1e-9, "{tier:?}");
    }
    let RotorModel::Table(table) = rotor_model(airframe, rotor, Some(RotorTier::Table))
        .unwrap()
        .unwrap()
    else {
        panic!("tier 1");
    };
    assert_eq!(table.points().count(), GENERATED_TABLE_POINTS);
}

#[test]
fn written_coefficients_and_tables_are_used_as_written() {
    let text = with_propeller(
        "model = \"coefficients\"",
        &format!("{COEFFICIENTS}{TABLE}"),
    );
    let loaded = load(&text).unwrap();
    let rotor = &loaded.airframe.rotors[0];
    let Some(RotorModel::Coefficients(coefficients)) =
        rotor_model(&loaded.airframe, rotor, None).unwrap()
    else {
        panic!("tier 0");
    };
    assert_eq!(coefficients.thrust_n_s2().to_bits(), 1.6e-5_f64.to_bits());
    assert_eq!(coefficients.torque_n_m_s2().to_bits(), 2.5e-7_f64.to_bits());
    let Some(RotorModel::Table(table)) =
        rotor_model(&loaded.airframe, rotor, Some(RotorTier::Table)).unwrap()
    else {
        panic!("tier 1");
    };
    assert_eq!(table.points().count(), 2);
    assert!((table.diameter_m() - 0.254).abs() < 1e-15);
    let per_rpm = with_propeller("", &COEFFICIENTS.replacen("N s^2/rad^2", "N/rpm^2", 1));
    let read = load(&per_rpm).unwrap();
    let rpm = 2.0 * PI / 60.0;
    let k_t = read.airframe.propellers["p10"].model.coefficients.unwrap();
    assert!((k_t.thrust_n_s2() - 1.6e-5 / (rpm * rpm)).abs() < 1e-15);
}

#[test]
fn without_a_model_a_rotor_has_none_unless_a_run_chooses_one() {
    let loaded = load(VALID).unwrap();
    let rotor = &loaded.airframe.rotors[0];
    assert_eq!(rotor_model(&loaded.airframe, rotor, None), Ok(None));
    assert_eq!(hover_calibration(&loaded.airframe, rotor), Ok(None));
    for (tier, field) in [
        (RotorTier::Coefficients, "coefficients"),
        (RotorTier::Table, "table"),
        (RotorTier::Bemt, "blade"),
        (RotorTier::BemtOblique, "blade"),
    ] {
        let error = rotor_model(&loaded.airframe, rotor, Some(tier)).unwrap_err();
        assert_eq!(
            error,
            RotorModelError::Missing {
                propeller: "p10".to_owned(),
                tier,
                field,
            }
        );
        assert_eq!(
            error.to_string(),
            format!(
                "propeller `p10`: the `{}` model needs `{field}`",
                tier.name()
            )
        );
    }
}

#[test]
fn a_model_without_its_data_is_refused() {
    for (model, field) in [
        ("coefficients", "coefficients"),
        ("table", "table"),
        ("bemt", "blade"),
        ("bemt-oblique", "blade"),
    ] {
        let text = with_propeller(&format!("model = \"{model}\""), "");
        assert_eq!(
            refusal(&text),
            (
                format!("propellers.p10.{field}"),
                format!("missing: the `{model}` model needs it")
            )
        );
        let bladed = with_propeller(&format!("model = \"{model}\""), BLADE);
        assert!(load(&bladed).is_ok(), "{model}");
    }
    let (path, reason) = refusal(&with_propeller("model = \"blade-element\"", ""));
    assert_eq!(path, "propellers.p10.model");
    assert_eq!(
        reason,
        "unknown model `blade-element`; expected coefficients, table, bemt, bemt-oblique"
    );
}

#[test]
fn dynamic_inflow_is_named_and_needs_tier_threes_blades() {
    let kind = |fields: &str, tables: &str| {
        let loaded = load(&with_propeller(fields, tables)).unwrap();
        loaded.airframe.propellers["p10"].model.inflow
    };
    let dynamic = "inflow = \"dynamic\"";
    assert_eq!(kind("", BLADE), None);
    assert_eq!(
        kind("inflow = \"quasi-steady\"", ""),
        Some(InflowKind::QuasiSteady)
    );
    assert_eq!(kind(dynamic, BLADE), Some(InflowKind::Dynamic));
    let named = format!("model = \"bemt-oblique\"\n{dynamic}");
    assert_eq!(kind(&named, BLADE), Some(InflowKind::Dynamic));
    let at = "propellers.p10.inflow".to_owned();
    for (fields, tables, reason) in [
        (dynamic.to_owned(), "", "`dynamic` inflow needs a `blade`"),
        (
            format!("model = \"bemt\"\n{dynamic}"),
            BLADE,
            "`dynamic` inflow needs the `bemt-oblique` model, not `bemt`",
        ),
        (
            "inflow = \"slow\"".to_owned(),
            BLADE,
            "unknown inflow `slow`; expected quasi-steady, dynamic",
        ),
    ] {
        let refused = refusal(&with_propeller(&fields, tables));
        assert_eq!(refused, (at.clone(), reason.to_owned()));
    }
}

/// The propeller's own choice is used unless the run makes another.
#[test]
fn a_run_overrides_the_propellers_inflow() {
    let fields = "model = \"bemt-oblique\"\ninflow = \"dynamic\"";
    let loaded = load(&with_propeller(fields, BLADE)).unwrap();
    let rotor = &loaded.airframe.rotors[0];
    let profile = |tier, inflow| {
        let choice = RotorChoice { tier, inflow };
        inflow_profile(&loaded.airframe, rotor, choice)
    };
    let hover = hover_calibration(&loaded.airframe, rotor).unwrap().unwrap();
    let blades = bladed_propeller(&loaded.airframe.propellers["p10"])
        .unwrap()
        .unwrap();
    let expected = blades.inflow_profile(hover.speed_rad_s, &sea_level());
    assert_eq!(profile(None, None).unwrap(), expected.ok());
    assert!(
        profile(Some(RotorTier::BemtOblique), None)
            .unwrap()
            .is_some()
    );
    assert_eq!(profile(None, Some(InflowKind::QuasiSteady)), Ok(None));
    assert!(profile(Some(RotorTier::Table), None).is_err());
    let unnamed = load(&with_propeller("", BLADE)).unwrap();
    let choice = RotorChoice {
        tier: None,
        inflow: Some(InflowKind::Dynamic),
    };
    let error = inflow_profile(&unnamed.airframe, &unnamed.airframe.rotors[0], choice).unwrap_err();
    assert_eq!(
        error.to_string(),
        "propeller `p10`: `dynamic` inflow needs the `bemt-oblique` model, and none is named"
    );
    let bare = load(&with_propeller("", "")).unwrap();
    let choice = RotorChoice {
        tier: Some(RotorTier::BemtOblique),
        ..choice
    };
    assert_eq!(
        inflow_profile(&bare.airframe, &bare.airframe.rotors[0], choice),
        Err(RotorModelError::Missing {
            propeller: "p10".to_owned(),
            tier: RotorTier::BemtOblique,
            field: "blade",
        })
    );
    let page = airframe_page(&loaded);
    assert!(page.contains("| dynamic inflow |"), "{page}");
    assert!(!airframe_page(&unnamed).contains("dynamic inflow"));
}

#[test]
fn blades_are_checked() {
    let unknown = with_propeller("", &BLADE.replace("e63", "naca0012"));
    assert_eq!(
        refusal(&unknown),
        (
            "propellers.p10.blade.airfoil".to_owned(),
            "unknown airfoil `naca0012`; built in: e63".to_owned()
        )
    );
    let one = BLADE.split("\n[[").take(2).collect::<Vec<_>>().join("\n[[");
    assert_eq!(
        refusal(&with_propeller("", &one)),
        (
            "propellers.p10.blade.stations".to_owned(),
            "a blade needs 2 to 64 stations; found 1".to_owned()
        )
    );
    let none = "\n[propellers.p10.blade]\nairfoil = \"e63\"\n";
    assert_eq!(
        refusal(&with_propeller("", none)).0,
        "propellers.p10.blade.stations"
    );
    let falling = BLADE.replacen("value = 1, unit", "value = 0.1, unit", 1);
    assert_eq!(
        refusal(&with_propeller("", &falling)),
        (
            "propellers.p10.blade.stations[1].radius_ratio.value".to_owned(),
            "radius ratios rise strictly within (0, 1]".to_owned()
        )
    );
    let beyond = BLADE.replacen("value = 1, unit", "value = 1.2, unit", 1);
    assert_eq!(
        refusal(&with_propeller("", &beyond)).0,
        "propellers.p10.blade.stations[1].radius_ratio.value"
    );
    let negative = BLADE.replacen("value = 0.04", "value = -0.04", 1);
    assert_eq!(
        refusal(&with_propeller("", &negative)).0,
        "propellers.p10.blade.stations[1].chord_ratio.value"
    );
    let meters = BLADE.replacen("unit = \"deg\"", "unit = \"m\"", 1);
    assert_eq!(
        refusal(&with_propeller("", &meters)).0,
        "propellers.p10.blade.stations[0].twist.unit"
    );
}

#[test]
fn tables_are_checked() {
    let level = TABLE.replacen("value = 0.6", "value = 0", 1);
    assert_eq!(
        refusal(&with_propeller("", &level)),
        (
            "propellers.p10.table[1].advance_ratio.value".to_owned(),
            "advance ratios rise strictly from point to point".to_owned()
        )
    );
    let one = TABLE.split("\n[[").take(2).collect::<Vec<_>>().join("\n[[");
    assert_eq!(
        refusal(&with_propeller("", &one)),
        (
            "propellers.p10.table".to_owned(),
            "an advance-ratio table needs 2 to 64 points; found 1".to_owned()
        )
    );
    let unit = TABLE.replacen("unit = \"1\"", "unit = \"m\"", 1);
    assert_eq!(
        refusal(&with_propeller("", &unit)).0,
        "propellers.p10.table[0].advance_ratio.unit"
    );
}

#[test]
fn coefficients_and_hinges_are_checked() {
    let force = COEFFICIENTS.replacen("N s^2/rad^2", "N", 1);
    assert_eq!(
        refusal(&with_propeller("", &force)).0,
        "propellers.p10.coefficients.thrust.unit"
    );
    let zero = COEFFICIENTS.replacen("value = 2.5e-7", "value = 0", 1);
    assert_eq!(
        refusal(&with_propeller("", &zero)).0,
        "propellers.p10.coefficients.torque.value"
    );
    let flap = "
[propellers.p10.flap]
lock_number = { value = 5, unit = \"1\", source = \"sheet\" }
frequency_ratio = { value = 1.2, unit = \"1\", source = \"sheet\" }
";
    assert_eq!(
        refusal(&with_propeller("", flap)),
        (
            "propellers.p10.flap".to_owned(),
            "a flap hinge needs a `blade`".to_owned()
        )
    );
    let hinged = load(&with_propeller("", &format!("{BLADE}{flap}"))).unwrap();
    assert!(hinged.airframe.propellers["p10"].model.flap.is_some());
    let stiff = flap.replacen("value = 1.2", "value = 0.9", 1);
    let (path, reason) = refusal(&with_propeller("", &format!("{BLADE}{stiff}")));
    assert_eq!(path, "propellers.p10.flap");
    assert!(reason.contains("frequency ratio"), "{reason}");
}

#[test]
fn a_hover_beyond_the_blades_is_an_error() {
    let text = with_propeller("", BLADE)
        .replacen(
            P10,
            "max_thrust = { value = 1e30, unit = \"kgf\", source = \"sheet\" }",
            1,
        )
        .replacen(
            "value = 1.5, unit = \"kg\"",
            "value = 1e28, unit = \"kg\"",
            1,
        );
    let loaded = load(&text).unwrap();
    let rotor = &loaded.airframe.rotors[0];
    let error = rotor_model(&loaded.airframe, rotor, Some(RotorTier::Coefficients)).unwrap_err();
    assert!(
        matches!(
            &error,
            RotorModelError::Rotor {
                propeller,
                error: RotorError::Range { .. },
            } if propeller == "p10"
        ),
        "{error:?}"
    );
    assert!(error.to_string().starts_with("propeller `p10`: "));
    assert!(hover_calibration(&loaded.airframe, rotor).is_err());
    assert!(rotor_model(&loaded.airframe, rotor, Some(RotorTier::Table)).is_err());
    assert!(rotor_model(&loaded.airframe, rotor, Some(RotorTier::Bemt)).is_ok());
}
