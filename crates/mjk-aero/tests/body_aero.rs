//! Body aerodynamics and ground effect (#24): the drag follows `−½ρ·(C_D·A)_i·|v|·v_i` along each
//! axis with its moment `r × F`, the ground-effect ratio equals Cheeseman and Bennett's expression
//! in hover and forward flight, is held and flagged below half a radius and flags a tilted rotor,
//! and the models refuse what they cannot use.

use core::f64::consts::PI;

use mjk_aero::body::{
    BodyError, GroundEffect, MAX_TILT_RAD, MIN_HEIGHT_RATIO, ParasiteDrag, ground_effect,
    hover_induced_m_s,
};
use mjk_math::{Body, Vec3};

const RHO: f64 = 1.225;
const AREAS_M2: [f64; 3] = [0.012, 0.015, 0.03];
const RADIUS_M: f64 = 0.127;

fn same(a: f64, b: f64, tolerance: f64) -> bool {
    (a - b).abs() <= tolerance * b.abs().max(1.0)
}

fn drag(lever_m: Vec3<Body>) -> Result<ParasiteDrag, BodyError> {
    ParasiteDrag::new(AREAS_M2, lever_m)
}

#[test]
fn drag_along_one_axis_is_half_rho_area_speed_squared() -> Result<(), BodyError> {
    let model = drag(Vec3::zero())?;
    for (axis, area) in AREAS_M2.into_iter().enumerate() {
        let mut velocity = [0.0; 3];
        if let Some(component) = velocity.get_mut(axis) {
            *component = -7.0;
        }
        let force = model.force_b(Vec3::from_array(velocity), RHO).to_array();
        let expected = 0.5 * RHO * area * 49.0;
        for (other, value) in force.into_iter().enumerate() {
            let wanted = if other == axis { expected } else { 0.0 };
            assert!(
                same(value, wanted, 1e-15),
                "axis {axis}: {value} vs {wanted}"
            );
        }
    }
    Ok(())
}

#[test]
fn drag_in_any_direction_uses_the_speed_and_each_component() -> Result<(), BodyError> {
    let model = drag(Vec3::zero())?;
    let velocity: Vec3<Body> = Vec3::new(3.0, -4.0, 12.0);
    let force = model.force_b(velocity, RHO);
    let speed = 13.0;
    let wanted = [
        -0.5 * RHO * 0.012 * speed * 3.0,
        0.5 * RHO * 0.015 * speed * 4.0,
        -0.5 * RHO * 0.03 * speed * 12.0,
    ];
    for (value, expected) in force.to_array().into_iter().zip(wanted) {
        assert!(same(value, expected, 1e-15), "{value} vs {expected}");
    }
    assert!(force.dot(velocity) < 0.0, "drag opposes the motion");
    let still = model.force_b(Vec3::zero(), RHO);
    assert!(still.norm() < 1e-300, "no drag at rest");
    Ok(())
}

#[test]
fn drag_scales_with_density() -> Result<(), BodyError> {
    let model = drag(Vec3::zero())?;
    let velocity: Vec3<Body> = Vec3::new(1.0, 2.0, -2.0);
    let sea = model.force_b(velocity, RHO);
    let thin = model.force_b(velocity, 0.5 * RHO);
    for (a, b) in sea.to_array().into_iter().zip(thin.to_array()) {
        assert!(same(a, 2.0 * b, 1e-15), "{a} vs 2·{b}");
    }
    Ok(())
}

#[test]
fn the_moment_is_the_lever_crossed_with_the_force() -> Result<(), BodyError> {
    let lever: Vec3<Body> = Vec3::new(0.0, 0.0, -0.01);
    let model = drag(lever)?;
    assert_eq!(model.lever_m(), lever);
    assert_eq!(
        model.area_m2().map(f64::to_bits),
        AREAS_M2.map(f64::to_bits)
    );
    let force = model.force_b(Vec3::new(10.0, 0.0, 0.0), RHO);
    let moment = model.moment_b(force);
    let pitch = -0.01 * force.x;
    let wanted = [0.0, pitch, 0.0];
    for (value, expected) in moment.to_array().into_iter().zip(wanted) {
        assert!(same(value, expected, 1e-15), "{value} vs {expected}");
    }
    assert!(
        moment.y > 0.0,
        "drag above the center of mass pitches nose up in forward flight"
    );
    let centered = drag(Vec3::zero())?.moment_b(force);
    assert!(centered.norm() < 1e-300, "no moment at the center of mass");
    Ok(())
}

/// If the center of mass moves, the force stays where it is, so its lever changes by as much.
#[test]
fn the_lever_follows_the_center_of_mass() -> Result<(), BodyError> {
    let mut model = drag(Vec3::new(0.1, 0.2, -0.3))?;
    model.recenter(Vec3::new(0.02, -0.01, 0.04));
    assert_eq!(model, drag(Vec3::new(0.1 - 0.02, 0.2 + 0.01, -0.3 - 0.04))?);
    Ok(())
}

#[test]
fn the_drag_model_refuses_bad_areas_and_levers() {
    for area in [-1e-6, f64::NAN, f64::INFINITY] {
        let refused = ParasiteDrag::new([0.01, area, 0.01], Vec3::zero());
        assert!(
            matches!(
                refused,
                Err(BodyError::Parameter {
                    name: "a drag area",
                    ..
                })
            ),
            "{area}: {refused:?}"
        );
    }
    let refused = ParasiteDrag::new(AREAS_M2, Vec3::new(0.0, f64::NAN, 0.0));
    assert!(matches!(
        refused,
        Err(BodyError::Parameter {
            name: "the center of pressure",
            ..
        })
    ));
    assert!(
        ParasiteDrag::new([0.0; 3], Vec3::zero()).is_ok(),
        "zero areas are allowed"
    );
}

/// Cheeseman and Bennett's ratio, written directly.
fn cheeseman_bennett(height_over_radius: f64, speed_over_induced: f64) -> f64 {
    let closeness = 1.0 / (4.0 * height_over_radius);
    1.0 / (1.0 - closeness * closeness / (1.0 + speed_over_induced * speed_over_induced))
}

#[test]
fn the_hover_ratio_is_cheeseman_and_bennett() -> Result<(), BodyError> {
    for height_over_radius in [0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 5.0] {
        let effect = ground_effect(RADIUS_M, height_over_radius * RADIUS_M, 0.0, 5.0, 0.0)?;
        let wanted = cheeseman_bennett(height_over_radius, 0.0);
        assert!(
            same(effect.ratio, wanted, 1e-15),
            "z/R = {height_over_radius}"
        );
        assert!(effect.is_valid(), "z/R = {height_over_radius} is in range");
    }
    let half = ground_effect(RADIUS_M, MIN_HEIGHT_RATIO * RADIUS_M, 0.0, 5.0, 0.0)?;
    assert!(same(half.ratio, 4.0 / 3.0, 1e-15), "{}", half.ratio);
    let one = ground_effect(1.0, 1.0, 0.0, 5.0, 0.0)?;
    assert!(same(one.ratio, 16.0 / 15.0, 1e-15), "{}", one.ratio);
    Ok(())
}

#[test]
fn forward_speed_weakens_the_ground_effect() -> Result<(), BodyError> {
    let induced = 6.0;
    let mut previous = f64::INFINITY;
    for speed_over_induced in [0.0, 0.5, 1.0, 2.0, 4.0] {
        let edgewise = speed_over_induced * induced;
        let effect = ground_effect(RADIUS_M, RADIUS_M, edgewise, induced, 0.0)?;
        let wanted = cheeseman_bennett(1.0, speed_over_induced);
        assert!(
            same(effect.ratio, wanted, 1e-15),
            "V/v = {speed_over_induced}"
        );
        assert!(effect.ratio < previous, "the ratio falls with speed");
        previous = effect.ratio;
    }
    let windmill = ground_effect(RADIUS_M, RADIUS_M, 5.0, 0.0, 0.0)?;
    assert!(
        same(windmill.ratio, 1.0, 1e-15),
        "no induced flow: no effect"
    );
    let neither = ground_effect(RADIUS_M, RADIUS_M, 0.0, 0.0, 0.0)?;
    assert!(
        same(neither.ratio, 16.0 / 15.0, 1e-15),
        "no flow at all: the hover ratio"
    );
    Ok(())
}

#[test]
fn below_half_a_radius_the_ratio_is_held_and_flagged() -> Result<(), BodyError> {
    let held = ground_effect(RADIUS_M, MIN_HEIGHT_RATIO * RADIUS_M, 2.0, 5.0, 0.0)?;
    assert!(!held.below_range, "half a radius is in range");
    for height in [0.49 * RADIUS_M, 0.1 * RADIUS_M, 0.0, -0.2] {
        let effect = ground_effect(RADIUS_M, height, 2.0, 5.0, 0.0)?;
        assert!(effect.below_range, "{height} m is below range");
        assert!(!effect.is_valid());
        assert_eq!(effect.ratio.to_bits(), held.ratio.to_bits(), "{height} m");
    }
    Ok(())
}

#[test]
fn a_tilted_rotor_is_flagged() -> Result<(), BodyError> {
    let level = ground_effect(RADIUS_M, RADIUS_M, 0.0, 5.0, MAX_TILT_RAD)?;
    assert!(!level.tilted, "thirty degrees is in range");
    let tilted = ground_effect(RADIUS_M, RADIUS_M, 0.0, 5.0, MAX_TILT_RAD + 1e-9)?;
    assert!(tilted.tilted && !tilted.is_valid());
    assert_eq!(
        tilted.ratio.to_bits(),
        level.ratio.to_bits(),
        "the tilt flags only"
    );
    assert!(same(MAX_TILT_RAD, PI / 6.0, 1e-15));
    Ok(())
}

#[test]
fn far_from_the_ground_the_ratio_tends_to_one() -> Result<(), BodyError> {
    let far = ground_effect(RADIUS_M, 1e6, 0.0, 5.0, 0.0)?;
    assert!(same(far.ratio, 1.0, 1e-12), "{}", far.ratio);
    let neutral = GroundEffect::default();
    assert_eq!(neutral.ratio.to_bits(), 1.0_f64.to_bits());
    assert!(neutral.is_valid());
    Ok(())
}

#[test]
fn the_ground_effect_refuses_bad_inputs() {
    let cases = [
        (0.0, 1.0, 0.0, 1.0, 0.0, "the rotor radius"),
        (f64::INFINITY, 1.0, 0.0, 1.0, 0.0, "the rotor radius"),
        (1.0, f64::NAN, 0.0, 1.0, 0.0, "the rotor height"),
        (1.0, 1.0, -1.0, 1.0, 0.0, "the edgewise speed"),
        (1.0, 1.0, 0.0, f64::NAN, 0.0, "the induced velocity"),
        (1.0, 1.0, 0.0, 1.0, -0.1, "the rotor tilt"),
    ];
    for (radius, height, edgewise, induced, tilt, wanted) in cases {
        let refused = ground_effect(radius, height, edgewise, induced, tilt);
        assert!(
            matches!(refused, Err(BodyError::Parameter { name, .. }) if name == wanted),
            "{wanted}: {refused:?}"
        );
    }
    let message = BodyError::Parameter {
        name: "the rotor radius",
        value: -1.0,
    }
    .to_string();
    assert_eq!(
        message,
        "the rotor radius must be finite and in range; found -1"
    );
}

#[test]
fn the_hover_induced_velocity_is_momentum_theory() {
    let thrust = 2.717;
    let induced = hover_induced_m_s(thrust, RADIUS_M, RHO);
    let disk = PI * RADIUS_M * RADIUS_M;
    assert!(same(2.0 * RHO * disk * induced * induced, thrust, 1e-14));
    assert_eq!(
        hover_induced_m_s(-1.0, RADIUS_M, RHO).to_bits(),
        0.0_f64.to_bits()
    );
    assert_eq!(
        hover_induced_m_s(0.0, RADIUS_M, RHO).to_bits(),
        0.0_f64.to_bits()
    );
}
