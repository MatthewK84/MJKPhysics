//! A multirotor's loads on its body (#24): the example quadrotor at its hover speed carries its
//! weight with no moment at every tier, the ground raises its thrust by Cheeseman and Bennett's
//! ratio, the yaw reaction follows the spin, a pitch rate is damped from tier 1 up, the drag acts at the center
//! of pressure, and every refusal is named.

use core::f64::consts::PI;

use mjk_aero::body::{GroundEffect, ParasiteDrag};
use mjk_aero::rotor::{QuadraticCoefficients, RelativeWind, RotorModel, RotorTier, Spin};
use mjk_dynamics::RigidBodyState;
use mjk_env::G0_M_S2;
use mjk_math::{Body, EulerAngles, Rotation, Vec3, World};
use mjk_sim::config::{Airframe, hover_calibration, load_airframe, sea_level};
use mjk_sim::vehicle::{
    MAX_ROTORS, Multirotor, UNIT_TOLERANCE, VehicleError, VehicleLoads, VehicleRotor,
};

const EXAMPLE: &str = include_str!("../../../airframes/example-quadrotor.toml");
const VALID: &str = include_str!("fixtures/airframe/valid.toml");
const RADIUS_M: f64 = 0.127;

/// A flap hinge for the example's propeller, so that tier 3 carries hub moments.
const FLAP: &str = "
[propellers.\"10x4.7\".flap]
lock_number = { value = 5, unit = \"1\", source = \"illustrative\" }
frequency_ratio = { value = 1.2, unit = \"1\", source = \"illustrative\" }
";

type Failure = Box<dyn std::error::Error>;

/// Why a test could not find the hover speed.
#[derive(Debug)]
struct NoCalibration;

impl std::fmt::Display for NoCalibration {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "the example has no hover calibration")
    }
}

impl std::error::Error for NoCalibration {}

fn example() -> Result<Airframe, Failure> {
    Ok(load_airframe("example-quadrotor.toml", EXAMPLE)?.airframe)
}

/// The rotor speed at which tier 2 carries a quarter of the weight in hover.
fn hover_speed(airframe: &Airframe) -> Result<f64, Failure> {
    let rotor = airframe.rotors.first().ok_or(NoCalibration)?;
    let calibration = hover_calibration(airframe, rotor)
        .map_err(|_| NoCalibration)?
        .ok_or(NoCalibration)?;
    Ok(calibration.speed_rad_s)
}

fn state(down_m: f64, velocity_w: Vec3<World>, attitude: EulerAngles) -> RigidBodyState {
    RigidBodyState {
        position_m: Vec3::new(0.0, 0.0, down_m),
        velocity_m_s: velocity_w,
        q_wb: Rotation::from_euler(attitude),
        omega_rad_s: Vec3::zero(),
    }
}

const LEVEL: EulerAngles = EulerAngles {
    yaw_rad: 0.0,
    pitch_rad: 0.0,
    roll_rad: 0.0,
};

fn hovering(down_m: f64) -> RigidBodyState {
    state(down_m, Vec3::zero(), LEVEL)
}

fn loads_at(
    vehicle: &Multirotor,
    at: &RigidBodyState,
    speed_rad_s: f64,
) -> Result<VehicleLoads, Failure> {
    let speeds = vec![speed_rad_s; vehicle.rotors().len()];
    Ok(vehicle.loads(at, &speeds, &sea_level())?)
}

fn same(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs().max(1.0)
}

#[test]
fn every_tier_hovers_the_example_with_no_moment() -> Result<(), Failure> {
    let airframe = example()?;
    let speed = hover_speed(&airframe)?;
    let weight = airframe.mass.mass_kg() * G0_M_S2;
    let mut tiers: Vec<Option<RotorTier>> = RotorTier::ALL.into_iter().map(Some).collect();
    tiers.push(None);
    for tier in tiers {
        let vehicle = Multirotor::from_airframe(&airframe, tier)?;
        let total = loads_at(&vehicle, &hovering(-1000.0), speed)?;
        let force = total.loads.force_w;
        assert!(
            same(-force.z, weight, 1e-6),
            "{tier:?}: {} vs {weight}",
            -force.z
        );
        assert!(force.x.abs() + force.y.abs() < 1e-9, "{tier:?}: {force:?}");
        let moment = total.loads.moment_b;
        assert!(moment.norm() < 1e-9, "{tier:?}: {moment:?}");
        for share in total.rotors.iter().take(4) {
            assert!(share.ground.is_valid(), "{tier:?}");
            assert!(same(share.ground.ratio, 1.0, 1e-7), "{tier:?}");
        }
        let unused = total.rotors.get(4..).unwrap_or_default();
        assert!(unused.iter().all(|share| share.force_b.norm() < 1e-300));
    }
    Ok(())
}

#[test]
fn the_example_reads_its_geometry_and_drag() -> Result<(), Failure> {
    let airframe = example()?;
    let vehicle = Multirotor::from_airframe(&airframe, None)?;
    let cg = airframe.mass.cg_m();
    let rotors = vehicle.rotors();
    assert_eq!(rotors.len(), 4);
    let spins: Vec<Spin> = rotors.iter().map(|rotor| rotor.spin).collect();
    let ccw = Spin::CounterClockwise;
    let cw = Spin::Clockwise;
    assert_eq!(spins, [ccw, ccw, cw, cw]);
    let first = rotors.first().ok_or(NoCalibration)?;
    assert!(same(first.radius_m, RADIUS_M, 1e-12), "{}", first.radius_m);
    assert!(
        same(first.hub_b.z, -0.035 - cg.z, 1e-12),
        "{:?}",
        first.hub_b
    );
    assert!(
        same(first.hub_b.x, 0.1591 - cg.x, 1e-12),
        "{:?}",
        first.hub_b
    );
    let drag = vehicle.drag().ok_or(NoCalibration)?;
    let areas = drag.area_m2();
    assert!(same(areas[2], 0.03, 1e-12), "{areas:?}");
    let lever = drag.lever_m();
    assert!(same(lever.z, -0.010 - cg.z, 1e-12), "{lever:?}");
    Ok(())
}

#[test]
fn the_ground_raises_the_thrust_by_cheeseman_and_bennett() -> Result<(), Failure> {
    let airframe = example()?;
    let vehicle = Multirotor::from_airframe(&airframe, None)?;
    let speed = hover_speed(&airframe)?;
    let far = loads_at(&vehicle, &hovering(-1000.0), speed)?;
    let hub_down = vehicle.rotors().first().map_or(0.0, |rotor| rotor.hub_b.z);
    for height_over_radius in [0.5, 1.0, 2.0] {
        let down = -height_over_radius * RADIUS_M - hub_down;
        let near = loads_at(&vehicle, &hovering(down), speed)?;
        let closeness = 1.0 / (4.0 * height_over_radius);
        let wanted = 1.0 / (1.0 - closeness * closeness);
        for share in near.rotors.iter().take(4) {
            assert!(
                same(share.ground.ratio, wanted, 1e-12),
                "z/R = {height_over_radius}"
            );
            assert!(share.ground.is_valid());
        }
        let ratio = near.loads.force_w.z / far.loads.force_w.z;
        assert!(
            same(ratio, wanted, 1e-7),
            "z/R = {height_over_radius}: {ratio}"
        );
        assert!(near.loads.moment_b.norm() < 1e-9);
    }
    let landed = loads_at(&vehicle, &hovering(0.0), speed)?;
    for share in landed.rotors.iter().take(4) {
        assert!(share.ground.below_range && !share.ground.tilted);
        assert!(same(share.ground.ratio, 4.0 / 3.0, 1e-12));
    }
    Ok(())
}

#[test]
fn a_steep_bank_flags_the_ground_effect() -> Result<(), Failure> {
    let airframe = example()?;
    let vehicle = Multirotor::from_airframe(&airframe, Some(RotorTier::Coefficients))?;
    let speed = hover_speed(&airframe)?;
    for (roll_deg, tilted) in [(25.0, false), (35.0, true)] {
        let bank = EulerAngles {
            roll_rad: roll_deg * PI / 180.0,
            ..LEVEL
        };
        let total = loads_at(&vehicle, &state(-1.0, Vec3::zero(), bank), speed)?;
        for share in total.rotors.iter().take(4) {
            assert_eq!(share.ground.tilted, tilted, "{roll_deg}°");
        }
    }
    Ok(())
}

#[test]
fn the_yaw_reaction_follows_the_spin() -> Result<(), Failure> {
    let airframe = example()?;
    let vehicle = Multirotor::from_airframe(&airframe, Some(RotorTier::Coefficients))?;
    let speed = hover_speed(&airframe)?;
    let at = hovering(-1000.0);
    let air = sea_level();
    let counter = vehicle.loads(&at, &[1.1 * speed, 1.1 * speed, speed, speed], &air)?;
    assert!(
        counter.loads.moment_b.z > 0.0,
        "counterclockwise rotors yaw the nose right"
    );
    let clockwise = vehicle.loads(&at, &[speed, speed, 1.1 * speed, 1.1 * speed], &air)?;
    assert!(clockwise.loads.moment_b.z < 0.0);
    let sum = counter.loads.moment_b.z + clockwise.loads.moment_b.z;
    assert!(sum.abs() < 1e-12, "{sum}");
    let front = vehicle.loads(&at, &[1.1 * speed, speed, 1.1 * speed, speed], &air)?;
    assert!(
        front.loads.moment_b.y > 0.0,
        "more thrust in front pitches the nose up"
    );
    Ok(())
}

#[test]
fn a_pitch_rate_is_damped() -> Result<(), Failure> {
    let airframe = example()?;
    let speed = hover_speed(&airframe)?;
    let mut at = hovering(-1000.0);
    at.omega_rad_s = Vec3::new(0.0, 2.0, 0.0);
    for tier in RotorTier::ALL {
        let vehicle = Multirotor::from_airframe(&airframe, Some(tier))?;
        let pitch = loads_at(&vehicle, &at, speed)?.loads.moment_b.y;
        if tier == RotorTier::Coefficients {
            assert!(
                pitch.abs() < 1e-12,
                "tier 0 ignores the axial wind: {pitch}"
            );
            continue;
        }
        assert!(
            pitch < 0.0,
            "{tier:?}: a nose-up rate meets a nose-down moment, {pitch}"
        );
    }
    Ok(())
}

#[test]
fn forward_flight_adds_drag_at_the_center_of_pressure() -> Result<(), Failure> {
    let airframe = example()?;
    let vehicle = Multirotor::from_airframe(&airframe, Some(RotorTier::BemtOblique))?;
    let speed = hover_speed(&airframe)?;
    let at = state(-1000.0, Vec3::new(5.0, 0.0, 0.0), LEVEL);
    let total = loads_at(&vehicle, &at, speed)?;
    let rho = sea_level().density_kg_m3;
    let wanted = -0.5 * rho * 0.012 * 25.0;
    assert!(same(total.drag_b.x, wanted, 1e-12), "{:?}", total.drag_b);
    assert!(total.drag_b.y.abs() + total.drag_b.z.abs() < 1e-15);
    assert!(
        total.loads.force_w.x < total.drag_b.x,
        "the rotors' H-force adds to the drag"
    );
    for share in total.rotors.iter().take(4) {
        assert!(share.force_b.x < 0.0, "{:?}", share.force_b);
        assert!(!share.validity.advance_ratio_above_limit);
    }
    let none = Multirotor::new(vehicle.rotors().to_vec(), None)?;
    let bare = loads_at(&none, &at, speed)?;
    let drag = vehicle.drag().ok_or(NoCalibration)?;
    let extra = total.loads.moment_b - bare.loads.moment_b;
    let lever = drag.moment_b(total.drag_b);
    for (value, expected) in extra.to_array().into_iter().zip(lever.to_array()) {
        assert!(same(value, expected, 1e-9), "{value} vs {expected}");
    }
    assert!(
        lever.y > 0.0,
        "drag above the center of mass pitches the nose up"
    );
    Ok(())
}

#[test]
fn a_falling_airframe_feels_only_its_drag() -> Result<(), Failure> {
    let airframe = example()?;
    let vehicle = Multirotor::from_airframe(&airframe, None)?;
    let at = state(-500.0, Vec3::new(0.0, 0.0, 10.0), LEVEL);
    let total = loads_at(&vehicle, &at, 0.0)?;
    let rho = sea_level().density_kg_m3;
    let wanted = -0.5 * rho * 0.03 * 100.0;
    assert!(
        same(total.loads.force_w.z, wanted, 1e-12),
        "{:?}",
        total.loads.force_w
    );
    assert!(
        total.loads.moment_b.norm() < 1e-15,
        "the drag is along the lever"
    );
    for share in total.rotors.iter().take(4) {
        assert!(
            share.force_b.norm() < 1e-300,
            "a stopped rotor carries nothing"
        );
        assert_eq!(share.ground, GroundEffect::default());
    }
    Ok(())
}

#[test]
fn a_heading_turns_the_force_but_not_the_body_loads() -> Result<(), Failure> {
    let airframe = example()?;
    let vehicle = Multirotor::from_airframe(&airframe, Some(RotorTier::BemtOblique))?;
    let speed = hover_speed(&airframe)?;
    let north = loads_at(
        &vehicle,
        &state(-1000.0, Vec3::new(4.0, 0.0, 1.0), LEVEL),
        speed,
    )?;
    let east_heading = EulerAngles {
        yaw_rad: 0.5 * PI,
        ..LEVEL
    };
    let east = state(-1000.0, Vec3::new(0.0, 4.0, 1.0), east_heading);
    let turned = loads_at(&vehicle, &east, speed)?;
    let pairs = north.loads.moment_b.to_array().into_iter();
    for (a, b) in pairs.zip(turned.loads.moment_b.to_array()) {
        assert!(same(a, b, 1e-9), "{a} vs {b}");
    }
    let (fa, fb) = (north.loads.force_w, turned.loads.force_w);
    assert!(same(fa.x, fb.y, 1e-9) && same(fa.y, -fb.x, 1e-9) && same(fa.z, fb.z, 1e-9));
    Ok(())
}

/// Tier 0 with `k_T = 1.5·10⁻⁵ N·s²` and `k_Q = 2.5·10⁻⁷ N·m·s²`.
fn quadratic() -> Result<RotorModel, Failure> {
    let coefficients = QuadraticCoefficients::new(1.5e-5, 2.5e-7)?;
    Ok(RotorModel::Coefficients(coefficients))
}

fn simple_rotor(
    hub_b: Vec3<Body>,
    axis_b: Vec3<Body>,
    radius_m: f64,
    model: &RotorModel,
) -> VehicleRotor {
    VehicleRotor {
        hub_b,
        axis_b,
        spin: Spin::CounterClockwise,
        radius_m,
        model: *model,
        inflow: None,
    }
}

#[test]
fn a_tilted_rotor_pushes_along_its_axis() -> Result<(), Failure> {
    let axis = Vec3::new(1.0, 0.0, -1.0)
        .normalized()
        .unwrap_or(Vec3::zero());
    let rotor = simple_rotor(Vec3::new(0.0, 0.2, 0.0), axis, 0.1, &quadratic()?);
    let vehicle = Multirotor::new(vec![rotor], None)?;
    let total = vehicle.loads(&hovering(-1000.0), &[400.0], &sea_level())?;
    let thrust = 1.5e-5 * 400.0 * 400.0;
    let force = total
        .rotors
        .first()
        .map_or(Vec3::zero(), |share| share.force_b);
    let expected = axis * thrust;
    for (value, wanted) in force.to_array().into_iter().zip(expected.to_array()) {
        assert!(same(value, wanted, 1e-6), "{value} vs {wanted}");
    }
    let lever = Vec3::new(0.0, 0.2, 0.0).cross(force);
    let reaction = axis * (-2.5e-7 * 400.0 * 400.0);
    let moment = total.loads.moment_b;
    for (value, wanted) in moment
        .to_array()
        .into_iter()
        .zip((lever + reaction).to_array())
    {
        assert!(same(value, wanted, 1e-6), "{value} vs {wanted}");
    }
    let tilted = total
        .rotors
        .first()
        .is_some_and(|share| share.ground.tilted);
    assert!(tilted, "forty-five degrees from the vertical");
    Ok(())
}

#[test]
fn the_vehicle_refuses_what_it_cannot_use() -> Result<(), Failure> {
    let up = Vec3::new(0.0, 0.0, -1.0);
    let model = quadratic()?;
    let good = simple_rotor(Vec3::zero(), up, 0.1, &model);
    let none = Multirotor::new(Vec::new(), None);
    assert_eq!(none, Err(VehicleError::RotorCount { rotors: 0 }));
    let many = Multirotor::new(vec![good; MAX_ROTORS + 1], None);
    assert_eq!(many, Err(VehicleError::RotorCount { rotors: 9 }));
    assert!(Multirotor::new(vec![good; MAX_ROTORS], None).is_ok());
    let bad = vec![
        simple_rotor(Vec3::zero(), Vec3::new(0.0, 0.0, -1.1), 0.1, &model),
        simple_rotor(Vec3::new(f64::NAN, 0.0, 0.0), up, 0.1, &model),
        simple_rotor(Vec3::zero(), up, 0.0, &model),
        simple_rotor(Vec3::zero(), up, f64::INFINITY, &model),
    ];
    for rotor in bad {
        let refused = Multirotor::new(vec![good, rotor], None);
        assert_eq!(
            refused,
            Err(VehicleError::Geometry { index: 1 }),
            "{rotor:?}"
        );
    }
    let vehicle = Multirotor::new(vec![good, good], None)?;
    let air = sea_level();
    let at = hovering(-10.0);
    let count = vehicle.loads(&at, &[100.0], &air);
    assert_eq!(
        count,
        Err(VehicleError::Speeds {
            expected: 2,
            found: 1
        })
    );
    let negative = vehicle.loads(&at, &[100.0, -1.0], &air);
    assert!(
        matches!(negative, Err(VehicleError::Rotor { index: 1, .. })),
        "{negative:?}"
    );
    let mut sunk = at;
    sunk.position_m = Vec3::new(0.0, 0.0, f64::NAN);
    let lost = vehicle.loads(&sunk, &[100.0, 100.0], &air);
    assert!(matches!(lost, Err(VehicleError::Body(_))), "{lost:?}");
    let drag = ParasiteDrag::new([0.01; 3], Vec3::zero());
    assert!(drag.is_ok());
    Ok(())
}

#[test]
fn an_airframe_without_rotor_models_is_refused() -> Result<(), Failure> {
    let airframe = load_airframe("valid.toml", VALID)?.airframe;
    let refused = Multirotor::from_airframe(&airframe, None);
    assert_eq!(refused, Err(VehicleError::NoModel { index: 0 }));
    Ok(())
}

#[test]
fn every_refusal_reads_plainly() {
    let messages = [
        (
            VehicleError::RotorCount { rotors: 9 },
            "a multirotor has 1 to 8 rotors; found 9",
        ),
        (
            VehicleError::Geometry { index: 2 },
            "rotor 2 needs a unit axis, a finite hub and a positive radius",
        ),
        (
            VehicleError::Speeds {
                expected: 4,
                found: 3,
            },
            "expected 4 rotor speeds; found 3",
        ),
        (
            VehicleError::NoModel { index: 1 },
            "rotor 1 has no rotor model",
        ),
    ];
    for (error, wanted) in messages {
        assert_eq!(error.to_string(), wanted);
    }
    let body = mjk_aero::body::ground_effect(0.0, 1.0, 0.0, 0.0, 0.0);
    if let Err(error) = body {
        let wrapped = VehicleError::Body(error).to_string();
        assert_eq!(wrapped, error.to_string());
    }
}

#[test]
fn each_share_is_the_rotors_loads_in_its_own_axes() -> Result<(), Failure> {
    let hinged = format!("{EXAMPLE}{FLAP}");
    let airframe = load_airframe("hinged.toml", &hinged)?.airframe;
    let vehicle = Multirotor::from_airframe(&airframe, Some(RotorTier::BemtOblique))?;
    let speed = hover_speed(&airframe)?;
    let at = state(-1000.0, Vec3::new(6.0, 0.0, -1.5), LEVEL);
    let total = loads_at(&vehicle, &at, speed)?;
    let air = sea_level();
    let wind = RelativeWind {
        axial_m_s: 1.5,
        edgewise_m_s: 6.0,
    };
    let x: Vec3<Body> = Vec3::new(1.0, 0.0, 0.0);
    for (rotor, share) in vehicle.rotors().iter().zip(&total.rotors) {
        let loads = rotor.model.loads(speed, wind, rotor.spin, &air)?;
        let z = rotor.axis_b;
        let y = z.cross(x);
        let force = z * (loads.thrust_n * share.ground.ratio) - x * loads.h_force_n
            + y * loads.side_force_n;
        let reaction = match rotor.spin {
            Spin::CounterClockwise => -loads.torque_n_m,
            Spin::Clockwise => loads.torque_n_m,
        };
        let moment = rotor.hub_b.cross(force)
            + z * reaction
            + x * loads.roll_moment_n_m
            + y * loads.pitch_moment_n_m;
        assert!(
            loads.roll_moment_n_m.abs() > 1e-6,
            "rigid blades carry hub moments"
        );
        for (value, wanted) in share.force_b.to_array().into_iter().zip(force.to_array()) {
            assert!(same(value, wanted, 1e-12), "{value} vs {wanted}");
        }
        for (value, wanted) in share.moment_b.to_array().into_iter().zip(moment.to_array()) {
            assert!(same(value, wanted, 1e-12), "{value} vs {wanted}");
        }
    }
    Ok(())
}

#[test]
fn an_axis_is_a_unit_vector_to_two_to_the_minus_forty() -> Result<(), Failure> {
    let model = quadratic()?;
    let at_limit = Vec3::new(0.0, 0.0, -(1.0 + UNIT_TOLERANCE));
    let beyond = Vec3::new(0.0, 0.0, -(1.0 + 2.0 * UNIT_TOLERANCE));
    let accepted = Multirotor::new(
        vec![simple_rotor(Vec3::zero(), at_limit, 0.1, &model)],
        None,
    );
    assert!(accepted.is_ok(), "{accepted:?}");
    let refused = Multirotor::new(vec![simple_rotor(Vec3::zero(), beyond, 0.1, &model)], None);
    assert_eq!(refused, Err(VehicleError::Geometry { index: 0 }));
    Ok(())
}

/// A rotor with half its propeller left gives half its loads, and one without gives none, Eq. (CRA-4);
/// the others give what they did.
#[test]
fn a_broken_propeller_gives_what_is_left_of_its_loads() -> Result<(), Failure> {
    let whole = Multirotor::from_airframe(&example()?, None)?;
    let mut broken = whole.clone();
    let mut left = [1.0; MAX_ROTORS];
    let [first, _, third, ..] = &mut left;
    (*first, *third) = (0.5, 0.0);
    broken.set_left(left);
    let at = state(-10.0, Vec3::new(4.0, 1.0, 0.0), LEVEL);
    let [before, after] = [&whole, &broken].map(|vehicle| loads_at(vehicle, &at, 500.0));
    let (before, after) = (before?, after?);
    let mut lost_f = Vec3::zero();
    let mut lost_m = Vec3::zero();
    for ((own, rest), share) in before.rotors.iter().zip(&after.rotors).zip(left).take(4) {
        assert!((rest.force_b - own.force_b * share).norm() < 1e-15);
        assert!((rest.moment_b - own.moment_b * share).norm() < 1e-15);
        assert!((rest.torque_n_m - own.torque_n_m * share).abs() < 1e-15);
        assert!(own.force_b.norm() > 1.0 && own.torque_n_m > 0.0);
        lost_f += own.force_b - rest.force_b;
        lost_m += own.moment_b - rest.moment_b;
    }
    let force = before.loads.force_w - after.loads.force_w;
    assert!((Vec3::from_array(force.to_array()) - lost_f).norm() < 1e-12);
    assert!((before.loads.moment_b - after.loads.moment_b - lost_m).norm() < 1e-12);
    Ok(())
}

/// Loads about a center of mass that has moved by `r` are the same forces, and the moment is less
/// `r × F`: the hubs and the drag stay where they are on the airframe.
#[test]
fn a_center_of_mass_that_moves_leaves_the_rotors_where_they_are() -> Result<(), Failure> {
    let airframe = example()?;
    let speed = hover_speed(&airframe)?;
    let by_m = Vec3::<Body>::new(0.02, -0.03, 0.01);
    let flying = state(-1000.0, Vec3::new(6.0, 2.0, 0.0), LEVEL);
    let whole = Multirotor::from_airframe(&airframe, None)?;
    let mut lighter = whole.clone();
    lighter.recenter(by_m);
    let [before, after] = [
        loads_at(&whole, &flying, speed)?.loads,
        loads_at(&lighter, &flying, speed)?.loads,
    ];
    assert!((after.force_w - before.force_w).norm() < 1e-12);
    let force_b = flying.q_wb.inverse().rotate(before.force_w);
    let wanted = before.moment_b - by_m.cross(force_b);
    assert!((wanted - before.moment_b).norm() > 0.1);
    assert!((after.moment_b - wanted).norm() < 1e-12, "{after:?}");
    Ok(())
}
