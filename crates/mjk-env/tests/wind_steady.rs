//! The steady wind, the turbulence's scales and the discrete gusts (#53).

use mjk_env::wind::{
    FT_M, Gust, GustShape, MAX_HEIGHT_M, MIN_HEIGHT_M, Profile, SHEAR_TOP_M, Scales, Spectrum,
    SteadyWind, WindError, WindField,
};
use mjk_math::{Vec3, World};

const LOG: Profile = Profile::Log { roughness_m: 0.05 };
const POWER: Profile = Profile::Power { exponent: 0.2 };

/// 8 m/s at 10 m from the east-southeast.
fn wind(profile: Profile) -> Result<SteadyWind, WindError> {
    SteadyWind::new(8.0, 2.0, 10.0, profile)
}

fn close(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} is not {b}");
}

#[test]
fn the_wind_blows_away_from_where_it_comes_from() -> Result<(), WindError> {
    // From the north it blows south, and from the east it blows west.
    for (from_deg, toward) in [
        (0.0, [-8.0, 0.0, 0.0]),
        (90.0, [0.0, -8.0, 0.0]),
        (225.0, [8.0 * 0.5_f64.sqrt(), 8.0 * 0.5_f64.sqrt(), 0.0]),
    ] {
        let from_rad = f64::to_radians(from_deg);
        let wind = SteadyWind::new(8.0, from_rad, 10.0, LOG)?;
        let error = wind.velocity_m_s(10.0) - Vec3::from_array(toward);
        assert!(error.norm() < 1e-12, "{from_deg}: {error:?}");
        close(wind.toward_w().norm(), 1.0, 1e-15);
    }
    Ok(())
}

#[test]
fn every_profile_has_its_speed_at_the_reference_height() -> Result<(), WindError> {
    for profile in [Profile::Uniform, LOG, POWER] {
        close(wind(profile)?.speed_m_s(10.0), 8.0, 1e-14);
    }
    Ok(())
}

#[test]
fn the_logarithmic_wind_grows_equally_with_every_doubling() -> Result<(), WindError> {
    let wind = wind(LOG)?;
    let step = 8.0 * libm::log(2.0) / libm::log(200.0);
    for height in [0.2, 1.0, 5.0, 40.0] {
        let grown = wind.speed_m_s(2.0 * height) - wind.speed_m_s(height);
        close(grown, step, 1e-13);
    }
    // Zero at the roughness length, below it, and below the ground.
    for height in [0.05, 0.01, 0.0, -3.0] {
        assert!(wind.speed_m_s(height).abs() < 1e-15);
    }
    Ok(())
}

#[test]
fn the_power_law_grows_by_the_same_factor_with_every_doubling() -> Result<(), WindError> {
    let wind = wind(POWER)?;
    for height in [0.2, 1.0, 5.0, 40.0] {
        let factor = wind.speed_m_s(2.0 * height) / wind.speed_m_s(height);
        close(factor, libm::pow(2.0, 0.2), 1e-14);
    }
    assert!(wind.speed_m_s(0.0).abs() < 1e-300);
    assert!(wind.speed_m_s(-1.0).abs() < 1e-300);
    Ok(())
}

#[test]
fn the_wind_stops_growing_at_a_thousand_feet() -> Result<(), WindError> {
    close(SHEAR_TOP_M, 304.8, 1e-12);
    for profile in [LOG, POWER] {
        let wind = wind(profile)?;
        assert!(wind.speed_m_s(300.0) < wind.speed_m_s(SHEAR_TOP_M));
        close(wind.speed_m_s(2000.0), wind.speed_m_s(SHEAR_TOP_M), 1e-15);
    }
    Ok(())
}

#[test]
fn a_calm_field_is_still_air() {
    let calm = SteadyWind::calm();
    // As a wind from the north would, it points south.
    assert!((calm.toward_w() - Vec3::new(-1.0, 0.0, 0.0)).norm() < 1e-300);
    for height in [-1.0, 0.0, 50.0] {
        assert!(calm.velocity_m_s(height).norm() < 1e-300);
    }
    let mut field = WindField::new(calm, None, Vec::new(), 1e-3);
    let sample = field.step(0.0, 5.0, Vec3::new(3.0, 1.0, 0.0));
    assert!(sample.at(Vec3::new(1.0, 2.0, 3.0)).norm() < 1e-300);
    assert!(sample.in_range);
    assert!(
        mjk_env::wind::WindSample::calm()
            .at(Vec3::new(1.0, 2.0, 3.0))
            .norm()
            < 1e-300
    );
}

#[test]
fn a_wind_that_makes_no_sense_is_refused() {
    let new = |speed, from, reference, profile| SteadyWind::new(speed, from, reference, profile);
    let log = |roughness_m| Profile::Log { roughness_m };
    let power = |exponent| Profile::Power { exponent };
    for (refused, name) in [
        (new(-0.1, 0.0, 10.0, LOG), "wind speed"),
        (new(f64::NAN, 0.0, 10.0, LOG), "wind speed"),
        (new(f64::INFINITY, 0.0, 10.0, LOG), "wind speed"),
        (new(5.0, f64::NAN, 10.0, LOG), "wind direction"),
        (new(5.0, 0.0, 0.0, Profile::Uniform), "reference height"),
        (new(5.0, 0.0, 10.0, log(0.0)), "roughness length"),
        (new(5.0, 0.0, 10.0, log(10.0)), "roughness length"),
        (new(5.0, 0.0, 10.0, power(-0.1)), "wind profile exponent"),
        (new(5.0, 0.0, 10.0, power(1.1)), "wind profile exponent"),
    ] {
        let error = refused.expect_err(name);
        assert!(matches!(error, WindError::Value { name: found, .. } if found == name));
        assert!(error.to_string().starts_with(&format!("a {name} of ")));
    }
    assert!(new(0.0, 0.0, 10.0, power(0.0)).is_ok());
    assert!(new(5.0, 0.0, 10.0, power(1.0)).is_ok());
}

#[test]
fn the_scales_follow_the_specification() {
    let at = |height_ft: f64| Scales::at(height_ft * FT_M, 10.0, 533.4);
    // At 1000 ft the turbulence becomes isotropic: every length 1000 ft, every intensity W20/10.
    let top = at(1000.0);
    for (value, expected) in [
        (top.horizontal_m, 304.8),
        (top.vertical_m, 304.8),
        (top.horizontal_m_s, 1.0),
        (top.vertical_m_s, 1.0),
    ] {
        close(value, expected, 1e-10);
    }
    // At 200 ft, by hand: 0.177 + 0.1646 = 0.3416.
    let low = at(200.0);
    close(low.vertical_m, 200.0 * FT_M, 1e-12);
    close(
        low.horizontal_m,
        200.0 * FT_M / libm::pow(0.3416, 1.2),
        1e-10,
    );
    close(low.horizontal_m_s, 1.0 / libm::pow(0.3416, 0.4), 1e-13);
    close(low.vertical_m_s, 1.0, 1e-15);
}

#[test]
fn the_scales_stop_at_ten_feet_and_go_straight_between_the_models() {
    let at = |height_m: f64| Scales::at(height_m, 10.0, 533.4);
    assert_eq!(at(0.0), at(MIN_HEIGHT_M));
    assert_eq!(at(-5.0), at(MIN_HEIGHT_M));
    assert_ne!(at(4.0), at(MIN_HEIGHT_M));
    close(MIN_HEIGHT_M, 3.048, 1e-15);
    close(MAX_HEIGHT_M, 304.8, 1e-12);
    // A quarter of the way from 1000 ft to 2000 ft.
    let between = at(1250.0 * FT_M);
    close(between.horizontal_m, 304.8 + 0.25 * (533.4 - 304.8), 1e-9);
    close(between.vertical_m, 304.8 + 0.25 * (533.4 - 304.8), 1e-9);
    close(between.horizontal_m_s, 1.0, 1e-12);
    assert_eq!(at(700.0), at(5000.0));
    close(at(700.0).horizontal_m, 533.4, 1e-9);
    close(Spectrum::Dryden.aloft_m(), 533.4, 1e-12);
    close(Spectrum::VonKarman.aloft_m(), 762.0, 1e-12);
}

const PEAK: Vec3<World> = Vec3::new(3.0, -4.0, 1.0);

fn gust(shape: GustShape) -> Result<Gust, WindError> {
    Gust::new(0.5, PEAK, 20.0, shape)
}

#[test]
fn a_gust_rises_as_one_minus_the_cosine() -> Result<(), WindError> {
    for shape in [GustShape::Step, GustShape::Pulse] {
        let gust = gust(shape)?;
        for (crossed, share) in [(-1.0, 0.0), (0.0, 0.0), (5.0, 0.146_446_609_4), (10.0, 0.5)] {
            let error = gust.velocity_m_s(crossed) - PEAK * share;
            assert!(error.norm() < 1e-9, "{shape:?} at {crossed}");
        }
        assert!((gust.velocity_m_s(20.0) - PEAK).norm() < 1e-14);
    }
    Ok(())
}

#[test]
fn a_step_stays_and_a_pulse_passes() -> Result<(), WindError> {
    let (step, pulse) = (gust(GustShape::Step)?, gust(GustShape::Pulse)?);
    assert!((step.velocity_m_s(35.0) - PEAK).norm() < 1e-14);
    assert!((pulse.velocity_m_s(35.0) - PEAK * 0.146_446_609_4).norm() < 1e-9);
    assert!(pulse.velocity_m_s(40.0).norm() < 1e-14);
    assert!(pulse.velocity_m_s(57.0).norm() < 1e-14);
    Ok(())
}

#[test]
fn a_gust_starts_on_time_and_is_crossed_at_the_airspeed() -> Result<(), WindError> {
    let calm = SteadyWind::calm();
    let mut field = WindField::new(calm, None, vec![gust(GustShape::Step)?], 0.1);
    let speeds: Vec<f64> = (0..12)
        .map(|k| {
            let sample = field.step(f64::from(k) * 0.1, 5.0, Vec3::new(0.0, 40.0, 0.0));
            assert!((sample.gust_m_s - sample.at(Vec3::new(1.0, 1.0, 1.0))).norm() < 1e-15);
            sample.gust_m_s.norm() / PEAK.norm()
        })
        .collect();
    // Nothing until 0.5 s, then 4 m of its 20 m at every step.
    for (k, speed) in (0_u32..).zip(&speeds) {
        let lengths = (0.2 * (f64::from(k) - 5.0)).clamp(0.0, 1.0);
        let expected = 0.5 * (1.0 - libm::cos(core::f64::consts::PI * lengths));
        close(*speed, expected, 1e-12);
    }
    Ok(())
}

/// A gust says what it is, and a wind how far each of its gusts has got: what is drawn follows from that.
#[test]
fn a_wind_tells_of_its_gusts() -> Result<(), WindError> {
    let mut field = WindField::new(SteadyWind::calm(), None, vec![gust(GustShape::Pulse)?], 0.1);
    let crossed =
        |wind: &WindField| -> Vec<f64> { wind.gusts().iter().map(Gust::crossed_m).collect() };
    let told: Vec<_> = field.gusts().iter().collect();
    let [only] = told.as_slice() else {
        panic!("one gust, not {}", told.len());
    };
    close(only.start_s(), 0.5, 1e-15);
    close(only.length_m(), 20.0, 1e-15);
    assert_eq!(only.peak_m_s(), PEAK);
    assert_eq!(only.shape(), GustShape::Pulse);
    // Nothing until 0.5 s, then 4 m at every step.
    for (time_s, expected) in [(0.4, 0.0), (0.5, 4.0), (0.6, 8.0)] {
        field.step(time_s, 5.0, Vec3::new(0.0, 40.0, 0.0));
        let [crossed_m] = crossed(&field).try_into().unwrap_or([f64::NAN]);
        close(crossed_m, expected, 1e-12);
    }
    Ok(())
}

#[test]
fn gusts_add_up_and_pass_even_a_vehicle_that_drifts() -> Result<(), WindError> {
    let two = vec![gust(GustShape::Step)?, gust(GustShape::Step)?];
    let steady = wind(Profile::Uniform)?;
    let drift = steady.velocity_m_s(5.0);
    let mut field = WindField::new(steady, None, two, 1.0);
    // The gusts start by 1 s and are 20 m long, crossed at 1 m/s.
    for k in 0..11 {
        field.step(f64::from(k), 5.0, drift);
    }
    let halfway = field.step(11.0, 5.0, drift);
    assert!((halfway.gust_m_s - PEAK).norm() < 1e-12);
    for k in 12..30 {
        field.step(f64::from(k), 5.0, drift);
    }
    let sample = field.step(30.0, 5.0, drift);
    assert!((sample.gust_m_s - PEAK * 2.0).norm() < 1e-13);
    assert!((sample.at(Vec3::zero()) - drift - PEAK * 2.0).norm() < 1e-13);
    assert_eq!(field.steady(), &steady);
    Ok(())
}

#[test]
fn the_wind_carries_a_gust_past_a_vehicle_that_holds_its_place() -> Result<(), WindError> {
    // In 8 m/s, 20 m of gust take 2.5 s: after 1.25 s it is halfway up.
    let gusts = vec![Gust::new(0.0, PEAK, 20.0, GustShape::Step)?];
    let mut field = WindField::new(wind(Profile::Uniform)?, None, gusts, 0.25);
    for k in 0..5 {
        field.step(f64::from(k) * 0.25, 5.0, Vec3::zero());
    }
    let sample = field.step(1.25, 5.0, Vec3::zero());
    assert!((sample.gust_m_s - PEAK * 0.5).norm() < 1e-13);
    Ok(())
}

#[test]
fn a_gust_that_makes_no_sense_is_refused() {
    let new = |start, peak, length| Gust::new(start, peak, length, GustShape::Step);
    for refused in [
        new(-1.0, PEAK, 20.0),
        new(f64::NAN, PEAK, 20.0),
        new(0.0, Vec3::new(f64::NAN, 0.0, 0.0), 20.0),
        new(0.0, PEAK, 0.0),
        new(0.0, PEAK, f64::INFINITY),
    ] {
        assert!(matches!(refused, Err(WindError::Value { .. })));
    }
    assert!(new(0.0, PEAK, 20.0).is_ok());
}

/// Every point of the aircraft meets the steady wind of its own height.
#[test]
fn each_point_meets_the_wind_at_its_height() -> Result<(), WindError> {
    let mut field = WindField::new(wind(LOG)?, None, Vec::new(), 1e-3);
    for height in [1.0, 2.5, 30.0] {
        let sample = field.step(0.0, height, Vec3::zero());
        for (down, ahead) in [(-0.9, 2.0), (0.0, 0.0), (0.9, -1.0)] {
            let met = sample.at(Vec3::new(ahead, ahead, down));
            let error = met - wind(LOG)?.velocity_m_s(height - down);
            assert!(error.norm() < 1e-12, "{height} m, {down} m down");
        }
    }
    Ok(())
}
