//! The turbulence study of [#53](https://github.com/MatthewK84/MJKPhysics/issues/53): the
//! spectral density and the variance of the generated turbulence beside the published spectra.
//!
//! An aircraft of 2.9 m span flies at 25 m/s, 50 m above the ground, in moderate turbulence for
//! 35 minutes. Welch's method estimates the density of the three gust velocities and of the
//! three rates; each band of frequencies must agree with the published density within four
//! standard errors, and 10 % more for von Kármán's, whose filters are rational approximations. The standard errors follow from the length of the flight, not from the
//! result.

pub mod welch;

use core::f64::consts::TAU;

use mjk_env::wind::{
    Gusts, Scales, Spectrum, Turbulence, TurbulenceData, WindError, rate_density, roll_rate_density,
};

use self::welch::{Density, SEGMENT, welch};
use super::determinism::{MASTER_SEED, PHYSICS_HZ};

/// The height of the flight above the ground, m.
const HEIGHT_M: f64 = 50.0;

/// Its airspeed, m/s.
const AIRSPEED_M_S: f64 = 25.0;

/// The aircraft's span, m: the Aerosonde's.
const SPAN_M: f64 = 2.9;

/// The wind at 20 ft in moderate turbulence: 30 kt, m/s.
const W20_M_S: f64 = 30.0 * 1852.0 / 3600.0;

/// Physics steps between the samples kept.
const KEPT_EVERY: u32 = 8;

/// The samples kept: 63 segments that overlap by half.
const SAMPLES: usize = 32 * SEGMENT;

/// The edges of the bands of frequencies, rad/s: three to a factor of ten.
const EDGES_RAD_S: [f64; 7] = [0.3, 0.65, 1.4, 3.0, 6.5, 14.0, 30.0];

/// Standard errors within which a value must agree.
const ERRORS: f64 = 4.0;

/// The largest share by which the formula of von Kármán's filters differs from his spectrum
/// while ωL/V is within [`KARMAN_REACH`].
const KARMAN_BAND: f64 = 0.10;

/// The same for the variance.
const KARMAN_VARIANCE: f64 = 0.04;

/// The largest ωL/V at which von Kármán's filters are checked.
const KARMAN_REACH: f64 = 20.0;

/// What is compared, with its unit: the gusts along, across and down, and the rates about the
/// same axes.
const NAMES: [(&str, &str); 6] = [
    ("Along the wind", "m/s"),
    ("Across the wind", "m/s"),
    ("Vertical", "m/s"),
    ("Rolling", "rad/s"),
    ("Pitching", "rad/s"),
    ("Yawing", "rad/s"),
];

/// A ratio of what was generated to what is published, and how far from one it may be.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ratio {
    /// Generated over published.
    pub value: f64,
    /// The relative standard error of the estimate.
    pub standard_error: f64,
    /// The share by which the filters' own formula may differ from the published one.
    pub allowance: f64,
    /// False beyond the range of von Kármán's filters.
    pub judged: bool,
}

impl Ratio {
    /// The largest distance from one that passes.
    #[must_use]
    pub fn limit(&self) -> f64 {
        ERRORS * self.standard_error + self.allowance
    }

    /// True if the ratio is within its limit, or not judged.
    #[must_use]
    pub fn passed(&self) -> bool {
        !self.judged || (self.value - 1.0).abs() <= self.limit()
    }
}

/// One quantity's comparison.
#[derive(Clone, Debug, PartialEq)]
pub struct StudyRow {
    /// The spectrum.
    pub spectrum: Spectrum,
    /// The quantity.
    pub name: &'static str,
    /// Its unit.
    pub unit: &'static str,
    /// The density in each band.
    pub bands: Vec<Ratio>,
    /// The standard deviation published, m/s or rad/s.
    pub intensity: f64,
    /// The variance.
    pub variance: Ratio,
}

/// The published density of quantity `index` of [`NAMES`] at `omega_rad_s`.
fn published(spectrum: Spectrum, scales: &Scales, index: usize, omega_rad_s: f64) -> f64 {
    let across =
        |sigma: f64, length_m: f64| spectrum.across(omega_rad_s, sigma, length_m / AIRSPEED_M_S);
    let (sigma, length_m) = (scales.horizontal_m_s, scales.horizontal_m);
    let (sigma_w, length_w_m) = (scales.vertical_m_s, scales.vertical_m);
    match index {
        0 => spectrum.along(omega_rad_s, sigma, length_m / AIRSPEED_M_S),
        1 => across(sigma, length_m),
        2 => across(sigma_w, length_w_m),
        3 => roll_rate_density(omega_rad_s, sigma_w, length_w_m, AIRSPEED_M_S, SPAN_M),
        4 => {
            let vertical = across(sigma_w, length_w_m);
            rate_density(omega_rad_s, vertical, AIRSPEED_M_S, 4.0 * SPAN_M)
        }
        _ => {
            let lateral = across(sigma, length_m);
            rate_density(omega_rad_s, lateral, AIRSPEED_M_S, 3.0 * SPAN_M)
        }
    }
}

/// The six quantities of `gusts`, in the order of [`NAMES`]. A density does not depend on the
/// sign, so the pitching gust is the slope as it is.
const fn quantities(gusts: &Gusts) -> [f64; 6] {
    let [along, across, down] = gusts.velocity_m_s;
    let [_, across_slope, down_slope] = gusts.slope_1_s;
    [
        along,
        across,
        down,
        gusts.roll_rad_s,
        down_slope,
        across_slope,
    ]
}

/// The turbulence of `spectrum` along the flight: a signal for each quantity.
fn flown(spectrum: Spectrum) -> Result<([Vec<f64>; 6], Scales), WindError> {
    let mut turbulence = Turbulence::new(TurbulenceData {
        spectrum,
        w20_m_s: W20_M_S,
        span_m: SPAN_M,
        physics_hz: PHYSICS_HZ,
        seed: MASTER_SEED,
    })?;
    let mut signals: [Vec<f64>; 6] = core::array::from_fn(|_| Vec::with_capacity(SAMPLES));
    for _ in 0..SAMPLES {
        let mut gusts = Gusts::default();
        for _ in 0..KEPT_EVERY {
            gusts = turbulence.step(HEIGHT_M, AIRSPEED_M_S);
        }
        for (signal, value) in signals.iter_mut().zip(quantities(&gusts)) {
            signal.push(value);
        }
    }
    Ok((signals, turbulence.scales(HEIGHT_M)))
}

/// The mean ratio of `density` to `published` over the lines from `low` to `high` rad/s, and how
/// many there are.
fn band(density: &Density, published: impl Fn(f64) -> f64, low: f64, high: f64) -> (f64, u32) {
    let (mut sum, mut lines) = (0.0, 0_u32);
    for (line, value) in (0_u32..).zip(&density.lines) {
        let omega = f64::from(line) * density.line_rad_s;
        if (low..high).contains(&omega) {
            sum += value / published(omega);
            lines += 1;
        }
    }
    (sum / f64::from(lines), lines)
}

/// The integral over all frequencies of `density` and of its square, over equal steps of the
/// frequency's logarithm.
fn integrals(density: impl Fn(f64) -> f64) -> [f64; 2] {
    const STEP: f64 = 0.01;
    let mut sums = [0.0; 2];
    for index in -1400..2000 {
        let omega = libm::exp(STEP * f64::from(index));
        let value = density(omega);
        for (sum, share) in sums.iter_mut().zip([value, value * value]) {
            *sum += share * omega * STEP;
        }
    }
    sums
}

/// Compares one quantity's `signal` with its published density.
fn row(spectrum: Spectrum, scales: &Scales, index: usize, signal: &[f64]) -> StudyRow {
    let dt_s = f64::from(KEPT_EVERY) / f64::from(PHYSICS_HZ);
    let density = welch(signal, dt_s);
    let of = |omega: f64| published(spectrum, scales, index, omega);
    // The rolling gusts have the same spectrum in both forms.
    let approximate = spectrum == Spectrum::VonKarman && index != 3;
    let allowed = |share: f64| if approximate { share } else { 0.0 };
    let (name, unit) = NAMES.get(index).copied().unwrap_or_default();
    let length_m = match index {
        2 | 4 => scales.vertical_m,
        _ => scales.horizontal_m,
    };
    let reach_rad_s = KARMAN_REACH * AIRSPEED_M_S / length_m;
    let bands = EDGES_RAD_S
        .iter()
        .zip(EDGES_RAD_S.iter().skip(1))
        .map(|(&low, &high)| {
            let (value, lines) = band(&density, of, low, high);
            Ratio {
                value,
                standard_error: density.standard_error(lines),
                allowance: allowed(KARMAN_BAND),
                judged: !approximate || high <= reach_rad_s,
            }
        })
        .collect();
    let [variance, squared] = integrals(of);
    let samples: f64 = signal.iter().map(|_| 1.0).sum();
    let found = signal.iter().map(|value| value * value).sum::<f64>() / samples;
    // Eq. (WIND-23): the variance of a Gaussian signal's sample variance.
    let standard_error = libm::sqrt(TAU * squared / (samples * dt_s)) / variance;
    StudyRow {
        spectrum,
        name,
        unit,
        bands,
        intensity: libm::sqrt(variance),
        variance: Ratio {
            value: found / variance,
            standard_error,
            allowance: allowed(KARMAN_VARIANCE),
            // The rates' variance is mostly beyond the filters' range.
            judged: !approximate || matches!(index, 0..=2),
        },
    }
}

/// The study: every quantity under both spectra.
///
/// # Errors
///
/// Only if the turbulence refused the study's own flight, which a test rules out.
pub fn turbulence_study() -> Result<Vec<StudyRow>, WindError> {
    let mut rows = Vec::with_capacity(2 * NAMES.len());
    for spectrum in [Spectrum::Dryden, Spectrum::VonKarman] {
        let (signals, scales) = flown(spectrum)?;
        for (index, signal) in signals.iter().enumerate() {
            rows.push(row(spectrum, &scales, index, signal));
        }
    }
    Ok(rows)
}

/// True if every judged ratio is within its limit.
#[must_use]
pub fn passed(rows: &[StudyRow]) -> bool {
    rows.iter()
        .all(|row| row.variance.passed() && row.bands.iter().all(Ratio::passed))
}

/// The ratio with its limit, in italics if it is not judged, or in bold if it fails.
fn cell(ratio: &Ratio) -> String {
    if !ratio.judged {
        return format!("*{:.2}*", ratio.value);
    }
    let text = format!("{:.2} ± {:.2}", ratio.value, ratio.limit());
    if ratio.passed() {
        text
    } else {
        format!("**{text}**")
    }
}

/// The table of one spectrum.
fn section(spectrum: Spectrum, rows: &[StudyRow]) -> String {
    let title = match spectrum {
        Spectrum::Dryden => "Dryden",
        Spectrum::VonKarman => "Von Kármán",
    };
    let edges = EDGES_RAD_S.iter().zip(EDGES_RAD_S.iter().skip(1));
    let bands: Vec<String> = edges
        .map(|(low, high)| format!(" {low}–{high} |"))
        .collect();
    let bands = bands.concat();
    let rule = "---:|".repeat(EDGES_RAD_S.len() + 1);
    let mut text = format!(
        "**{title}.** Generated over published, with the largest difference that passes:\n\n\
         | Gust | Published σ |{bands} Variance |\n|---|{rule}\n"
    );
    for row in rows.iter().filter(|row| row.spectrum == spectrum) {
        let ratios = row.bands.iter().chain([&row.variance]);
        let cells: Vec<String> = ratios.map(cell).collect();
        let sigma = format!("{:.3} {}", row.intensity, row.unit);
        text += &[
            "| ",
            row.name,
            " | ",
            &sigma,
            " | ",
            &cells.join(" | "),
            " |\n",
        ]
        .concat();
    }
    text
}

/// The study as Markdown, as `mjk validate turbulence` prints it and the book includes it.
#[must_use]
pub fn markdown(rows: &[StudyRow]) -> String {
    let minutes = f64::from(KEPT_EVERY) * 32.0 * libm::exp2(13.0) / f64::from(PHYSICS_HZ) / 60.0;
    let verdict = if passed(rows) { "Pass" } else { "Fail" };
    format!(
        "{minutes:.0} minutes at {AIRSPEED_M_S} m/s, {HEIGHT_M} m above the ground, with \
         {W20_M_S:.1} m/s of wind at 20 ft. Bands are in rad/s.\n\n{}\n{}\n**{verdict}.**\n",
        section(Spectrum::Dryden, rows),
        section(Spectrum::VonKarman, rows),
    )
}
