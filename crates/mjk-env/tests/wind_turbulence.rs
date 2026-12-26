//! The turbulence (#53) against a second simulation of the published filters, written in another
//! form and stepped with RK4, that takes the same random draws; and its intensity over many runs.

use core::f64::consts::PI;

use mjk_env::wind::{
    FT_M, Gust, GustShape, Gusts, MAX_AIRSPEED_M_S, MIN_AIRSPEED_M_S, MIN_SPAN_M, Profile,
    Spectrum, SteadyWind, Turbulence, TurbulenceData, WindError, WindField, rate_density,
    roll_rate_density,
};
use mjk_math::{StateHash, StateHasher, Vec3, World, Xoshiro256StarStar};

const DATA: TurbulenceData = TurbulenceData {
    spectrum: Spectrum::Dryden,
    w20_m_s: 10.0,
    span_m: 1.5,
    physics_hz: 1000,
    seed: 53,
};

/// `x²`.
fn squared(x: f64) -> f64 {
    x * x
}

fn close(a: f64, b: f64, tolerance: f64) {
    assert!((a - b).abs() <= tolerance, "{a} is not {b}");
}

/// A published filter `gain·(n₀ + n₁s + n₂s²)/(1 + d₁s + d₂s² + d₃s³)` in observer form, with a
/// lagged copy of its output, stepped by RK4 at a tenth of the physics step.
struct Reference {
    gain: f64,
    numerator: [f64; 3],
    denominator: [f64; 3],
    lag_s: f64,
    state: [f64; 4],
}

/// `x + f·k`.
fn add(mut x: [f64; 4], k: [f64; 4], f: f64) -> [f64; 4] {
    for (value, rate) in x.iter_mut().zip(k) {
        *value += f * rate;
    }
    x
}

impl Reference {
    fn output(&self) -> f64 {
        let [output, ..] = self.state;
        output
    }

    fn rate(&self, [y, second, third, lagged]: [f64; 4], u: f64) -> [f64; 4] {
        let [n0, n1, n2] = self.numerator;
        let [d1, d2, d3] = self.denominator;
        [
            second + (n2 * u - d2 * y) / d3,
            third + (n1 * u - d1 * y) / d3,
            (n0 * u - y) / d3,
            (y - lagged) / self.lag_s,
        ]
    }

    /// Steps `dt_s` under white noise of one-sided density 1 per rad/s, held for the step.
    fn step(&mut self, dt_s: f64, normal: f64) {
        let u = self.gain * (PI / dt_s).sqrt() * normal;
        let h = dt_s / 10.0;
        for _ in 0..10 {
            let x = self.state;
            let k1 = self.rate(x, u);
            let k2 = self.rate(add(x, k1, h / 2.0), u);
            let k3 = self.rate(add(x, k2, h / 2.0), u);
            let k4 = self.rate(add(x, k3, h), u);
            let mean = add(add(k1, k2, 2.0), add(k4, k3, 2.0), 1.0);
            self.state = add(x, mean, h / 6.0);
        }
    }

    /// The output's derivative, averaged over the lag.
    fn slope(&self) -> f64 {
        let [output, .., lagged] = self.state;
        (output - lagged) / self.lag_s
    }
}

/// The published filter along the flight for a time scale `t`; the Dryden filter times a common
/// factor, to fill three states.
fn along(spectrum: Spectrum, sigma: f64, t: f64, lag_s: f64) -> Reference {
    let e = 0.03 * t;
    let (n1, d1, d2) = match spectrum {
        Spectrum::Dryden => (0.0, t, 0.0),
        Spectrum::VonKarman => (0.25 * t, 1.357 * t, 0.1987 * t * t),
    };
    // Times (1 + e·s)/(1 + e·s), and for Dryden's single pole (1 + 2e·s)/(1 + 2e·s) too.
    let f = if d2 > 0.0 { 0.0 } else { 2.0 * e };
    let (n2, n1) = (n1 * f, n1 + f);
    let (d2, d1) = (d2 + d1 * f, d1 + f);
    Reference {
        gain: sigma * (2.0 * t / PI).sqrt(),
        numerator: [1.0, n1 + e, n2 + n1 * e],
        denominator: [d1 + e, d2 + d1 * e, d2 * e],
        lag_s,
        state: [0.0; 4],
    }
}

/// The published filter across the flight for a time scale `t`.
fn across(spectrum: Spectrum, sigma: f64, t: f64, lag_s: f64) -> Reference {
    let r3 = 3.0_f64.sqrt();
    let (numerator, denominator) = match spectrum {
        // Times (1 + t·s/2)/(1 + t·s/2), to fill three states.
        Spectrum::Dryden => (
            [1.0, (r3 + 0.5) * t, 0.5 * r3 * t * t],
            [2.5 * t, 2.0 * t * t, 0.5 * t * t * t],
        ),
        Spectrum::VonKarman => (
            [1.0, 2.7478 * t, 0.3398 * t * t],
            [2.9958 * t, 1.9754 * t * t, 0.1539 * t * t * t],
        ),
    };
    Reference {
        gain: sigma * (t / PI).sqrt(),
        numerator,
        denominator,
        lag_s,
        state: [0.0; 4],
    }
}

/// The published filter of the rolling gusts, as a lag in the first state.
struct RollReference {
    gain: f64,
    lag_s: f64,
    value: f64,
}

impl RollReference {
    fn step(&mut self, dt_s: f64, normal: f64) {
        let u = self.gain * (PI / dt_s).sqrt() * normal;
        self.value = u + (self.value - u) * libm::exp(-dt_s / self.lag_s);
    }
}

/// The normal draws of the stream `name`, past the `started` ones that set the first state.
fn stream(name: &str, started: usize) -> Xoshiro256StarStar {
    let mut stream = Xoshiro256StarStar::named(DATA.seed, name);
    for _ in 0..started {
        stream.next_gaussian();
    }
    stream
}

/// The model and the reference from the same draws, after the first state has faded: `height_m`
/// and `airspeed_m_s` are low and fast, so that takes seconds. `used_m_s` is the airspeed the
/// filters run at.
fn against_reference(
    spectrum: Spectrum,
    height_m: f64,
    airspeed_m_s: f64,
    used_m_s: f64,
) -> Result<(), WindError> {
    let data = TurbulenceData { spectrum, ..DATA };
    let mut model = Turbulence::new(data)?;
    let (dt, v, b) = (1e-3, used_m_s, data.span_m);
    let h_ft = height_m / FT_M;
    let sigma_w = 0.1 * data.w20_m_s;
    let sigma_u = sigma_w / libm::pow(0.177 + 0.000_823 * h_ft, 0.4);
    let length_u = FT_M * h_ft / libm::pow(0.177 + 0.000_823 * h_ft, 1.2);
    let (yaw_lag, pitch_lag) = (3.0 * b / (PI * v), 4.0 * b / (PI * v));
    let mut references = [
        along(spectrum, sigma_u, length_u / v, yaw_lag),
        across(spectrum, sigma_u, length_u / v, yaw_lag),
        across(spectrum, sigma_w, height_m / v, pitch_lag),
    ];
    let mut roll = RollReference {
        gain: sigma_w * (0.8 / v).sqrt() * libm::pow(PI / (4.0 * b), 1.0 / 6.0)
            / libm::cbrt(height_m),
        lag_s: pitch_lag,
        value: 0.0,
    };
    let mut streams = [
        stream("wind/along", 2),
        stream("wind/across", 3),
        stream("wind/down", 3),
    ];
    let mut rolling = stream("wind/roll", 1);
    let mut largest: f64 = 0.0;
    for tick in 0..16_000 {
        let gusts = model.step(height_m, airspeed_m_s);
        for (reference, draws) in references.iter_mut().zip(&mut streams) {
            reference.step(dt, draws.next_gaussian());
        }
        roll.step(dt, rolling.next_gaussian());
        if tick < 15_000 {
            continue;
        }
        let found = gusts.velocity_m_s.iter().zip(gusts.slope_1_s);
        for ((velocity, slope), reference) in found.zip(&references) {
            close(*velocity, reference.output(), 1e-7);
            close(slope, reference.slope() / v, 1e-7);
            largest = largest.max(slope.abs());
        }
        close(gusts.roll_rad_s, roll.value, 1e-9);
    }
    assert!(largest > 0.05, "there was something to compare: {largest}");
    Ok(())
}

#[test]
fn dryden_turbulence_is_the_published_filters() -> Result<(), WindError> {
    against_reference(Spectrum::Dryden, 5.0, 60.0, 60.0)
}

#[test]
fn von_karman_turbulence_is_the_published_filters() -> Result<(), WindError> {
    against_reference(Spectrum::VonKarman, 4.0, 80.0, 80.0)
}

#[test]
fn a_faster_aircraft_flies_the_filters_at_their_limit() -> Result<(), WindError> {
    against_reference(Spectrum::Dryden, 4.0, 130.0, MAX_AIRSPEED_M_S)
}

/// The variances, over many seeds, of the velocities and the roll rate after `steps`.
fn ensemble(spectrum: Spectrum, steps: u32) -> Result<[f64; 4], WindError> {
    const RUNS: u32 = 20_000;
    let mut sums = [0.0; 4];
    for seed in 0..RUNS {
        let seed = u64::from(seed);
        let mut model = Turbulence::new(TurbulenceData {
            spectrum,
            seed,
            ..DATA
        })?;
        let mut gusts = Gusts::default();
        for _ in 0..steps {
            gusts = model.step(5.0, 60.0);
        }
        let [u, v, w] = gusts.velocity_m_s;
        for (sum, value) in sums.iter_mut().zip([u, v, w, gusts.roll_rad_s]) {
            *sum += value * value;
        }
    }
    Ok(sums.map(|sum| sum / f64::from(RUNS)))
}

#[test]
fn the_turbulence_is_as_strong_at_the_start_as_later() -> Result<(), WindError> {
    // Four standard errors of a variance over 20 000 runs are 4 %.
    let scales = Turbulence::new(DATA)?.scales(5.0);
    let (u, w) = (squared(scales.horizontal_m_s), squared(scales.vertical_m_s));
    let (length, span) = (scales.vertical_m, DATA.span_m);
    let ratio = libm::cbrt(PI * length / (4.0 * span));
    let p = w * 0.1 * PI * PI * ratio / (length * span);
    for (spectrum, [along, across]) in [
        (Spectrum::Dryden, [1.0, 1.0]),
        (Spectrum::VonKarman, [0.9687, 0.9623]),
    ] {
        for steps in [1, 60] {
            let expected = [along * u, across * u, across * w, p];
            for (found, wanted) in ensemble(spectrum, steps)?.iter().zip(expected) {
                close(found / wanted, 1.0, 0.04);
            }
        }
    }
    Ok(())
}

#[test]
fn a_slow_aircraft_is_out_of_range() -> Result<(), WindError> {
    let mut model = Turbulence::new(DATA)?;
    let limit = 3.0 * model.scales(50.0).horizontal_m_s;
    assert!(model.step(50.0, limit * 1.001).frozen);
    assert!(!model.step(50.0, limit * 0.999).frozen);
    // In weak turbulence the least airspeed decides.
    let mut weak = Turbulence::new(TurbulenceData {
        w20_m_s: 0.5,
        ..DATA
    })?;
    assert!(weak.step(50.0, MIN_AIRSPEED_M_S).frozen);
    assert!(!weak.step(50.0, 0.99 * MIN_AIRSPEED_M_S).frozen);
    Ok(())
}

#[test]
fn an_aircraft_at_rest_meets_the_gusts_of_the_least_airspeed() -> Result<(), WindError> {
    let (mut still, mut slow) = (Turbulence::new(DATA)?, Turbulence::new(DATA)?);
    for _ in 0..50 {
        let (a, b) = (still.step(5.0, 0.0), slow.step(5.0, MIN_AIRSPEED_M_S));
        assert_eq!(a, Gusts { frozen: false, ..b });
    }
    assert_eq!(still.data(), &DATA);
    Ok(())
}

#[test]
fn turbulence_that_makes_no_sense_is_refused() -> Result<(), WindError> {
    for (data, message) in [
        (
            TurbulenceData {
                w20_m_s: -1.0,
                ..DATA
            },
            "a wind at 20 ft of -1",
        ),
        (
            TurbulenceData {
                span_m: 0.09,
                ..DATA
            },
            "a span of 0.09",
        ),
        (
            TurbulenceData {
                span_m: f64::NAN,
                ..DATA
            },
            "a span of NaN",
        ),
        (
            TurbulenceData {
                physics_hz: 999,
                ..DATA
            },
            "turbulence needs a physics rate",
        ),
    ] {
        let error: WindError = Turbulence::new(data).expect_err(message);
        assert!(error.to_string().starts_with(message), "{error}");
    }
    let least = TurbulenceData {
        span_m: MIN_SPAN_M,
        w20_m_s: 0.0,
        ..DATA
    };
    let gusts = Turbulence::new(least)?.step(5.0, 20.0);
    assert!(gusts.velocity_m_s.iter().all(|v| v.abs() < 1e-300));
    Ok(())
}

/// The integral over frequency of the density `density`.
fn integral(density: impl Fn(f64) -> f64) -> f64 {
    // Equal steps in the logarithm of the frequency.
    let step: f64 = 1e-3;
    (-14_000..30_000)
        .map(|k| {
            let omega = libm::exp(f64::from(k) * step);
            density(omega) * omega * step
        })
        .sum()
}

#[test]
fn every_spectrum_holds_its_whole_intensity() {
    for spectrum in [Spectrum::Dryden, Spectrum::VonKarman] {
        close(integral(|w| spectrum.along(w, 1.5, 2.0)), 2.25, 1e-4);
        close(integral(|w| spectrum.across(w, 1.5, 2.0)), 2.25, 1e-4);
    }
}

#[test]
fn the_spectra_match_values_worked_by_hand() {
    // At ω = 1/τ with σ = 1 and τ = 1.
    let (one, x) = (1.0, squared(1.339));
    close(Spectrum::Dryden.along(one, one, one), 1.0 / PI, 1e-15);
    close(Spectrum::Dryden.across(one, one, one), 1.0 / PI, 1e-15);
    // At twice that frequency, 1 + 3·4 over (1 + 4)².
    close(
        Spectrum::Dryden.across(2.0, one, one),
        13.0 / 25.0 / PI,
        1e-15,
    );
    let along = 2.0 / PI / libm::pow(1.0 + x, 5.0 / 6.0);
    close(Spectrum::VonKarman.along(one, one, one), along, 1e-15);
    let across = (1.0 + 8.0 * x / 3.0) / PI / libm::pow(1.0 + x, 11.0 / 6.0);
    close(Spectrum::VonKarman.across(one, one, one), across, 1e-15);
    // The rolling gusts' level at zero frequency, and half of it at the wing's corner.
    let (l, v, b) = (8.0, 20.0, 1.5);
    let level = 4.0 * 0.8 * libm::cbrt(PI * l / (4.0 * b)) / (l * v);
    close(roll_rate_density(0.0, 2.0, l, v, b), level, 1e-15);
    let corner = PI * v / (4.0 * b);
    close(roll_rate_density(corner, 2.0, l, v, b), level / 2.0, 1e-15);
    // A velocity's density times the square of the wave number, halved at the corner.
    let yaw_corner = PI * v / (3.0 * b);
    close(
        rate_density(yaw_corner, 5.0, v, 3.0 * b),
        2.5 * squared(yaw_corner / v),
        1e-12,
    );
    close(
        rate_density(1e-3, 5.0, v, 3.0 * b),
        5.0 * squared(1e-3 / v),
        1e-14,
    );
}

/// The wind blows toward the east here, at 6 m/s.
fn eastward() -> Result<SteadyWind, WindError> {
    SteadyWind::new(6.0, 1.5 * PI, 10.0, Profile::Uniform)
}

#[test]
fn the_field_turns_the_gusts_into_the_world() -> Result<(), WindError> {
    let mut model = Turbulence::new(DATA)?;
    let mut field = WindField::new(eastward()?, Some(Turbulence::new(DATA)?), Vec::new(), 1e-3);
    // Along the wind is east, and to its right is south. Through the air, the aircraft flies
    // north and climbs.
    let velocity: Vec3<World> = Vec3::new(20.0, 0.0, -5.0);
    let drift = eastward()?.velocity_m_s(30.0);
    for tick in 0..20 {
        let gusts = model.step(30.0, velocity.norm());
        let sample = field.step(f64::from(tick) * 1e-3, 30.0, velocity + drift);
        let [u, v, w] = gusts.velocity_m_s;
        assert!((sample.gust_m_s - Vec3::new(-v, u, w)).norm() < 1e-12);
        // To the right of the flight is east: the gust along the wind yaws the aircraft.
        let [du, _, dw] = gusts.slope_1_s;
        let expected = Vec3::new(gusts.roll_rad_s, -dw, du);
        assert!((sample.rotation_rad_s - expected).norm() < 1e-12);
        // The air at a point ahead: the gust there differs by the slope times the distance.
        let ahead = sample.at(Vec3::new(2.0, 0.0, 0.0)) - sample.at(Vec3::zero());
        assert!((ahead - Vec3::new(0.0, 2.0 * du, 2.0 * dw)).norm() < 1e-12);
        assert!(sample.in_range);
    }
    Ok(())
}

#[test]
fn an_aircraft_that_drifts_with_the_wind_faces_it() -> Result<(), WindError> {
    let mut model = Turbulence::new(DATA)?;
    let mut field = WindField::new(eastward()?, Some(Turbulence::new(DATA)?), Vec::new(), 1e-3);
    let gusts = model.step(30.0, 1.0);
    let drift = eastward()?.velocity_m_s(30.0);
    // Against the wind is west, and to its right is north.
    let sample = field.step(0.0, 30.0, drift + Vec3::new(0.0, 0.0, 1.0));
    let [_, dv, dw] = gusts.slope_1_s;
    let expected = Vec3::new(-dw, -gusts.roll_rad_s, -dv);
    assert!((sample.rotation_rad_s - expected).norm() < 1e-12);
    assert!(!sample.in_range);
    Ok(())
}

#[test]
fn turbulence_is_in_range_between_ten_and_a_thousand_feet() -> Result<(), WindError> {
    let mut field = WindField::new(eastward()?, Some(Turbulence::new(DATA)?), Vec::new(), 1e-3);
    let fast = Vec3::new(30.0, 6.0, 0.0);
    for (height, in_range) in [(3.0, false), (3.1, true), (304.0, true), (305.0, false)] {
        assert_eq!(field.step(0.0, height, fast).in_range, in_range, "{height}");
    }
    Ok(())
}

#[test]
fn a_gust_under_way_changes_the_hash() -> Result<(), WindError> {
    let gust = Gust::new(0.0, Vec3::new(1.0, 0.0, 0.0), 5.0, GustShape::Step)?;
    let mut field = WindField::new(eastward()?, None, vec![gust], 1e-3);
    let before = hash(&field);
    field.step(0.0, 5.0, Vec3::zero());
    assert_ne!(before, hash(&field));
    Ok(())
}

fn hash(field: &WindField) -> u64 {
    let mut hasher = StateHasher::new();
    field.hash_state(&mut hasher);
    hasher.finish()
}

#[test]
fn the_same_seed_repeats_and_another_does_not() -> Result<(), WindError> {
    let hashed = |seed| {
        let data = TurbulenceData { seed, ..DATA };
        let mut field = WindField::new(eastward()?, Some(Turbulence::new(data)?), Vec::new(), 1e-3);
        for tick in 0..10 {
            field.step(f64::from(tick) * 1e-3, 30.0, Vec3::new(20.0, 0.0, 0.0));
        }
        Ok(hash(&field))
    };
    assert_eq!(hashed(1)?, hashed(1)?);
    assert_ne!(hashed(1)?, hashed(2)?);
    Ok(())
}
