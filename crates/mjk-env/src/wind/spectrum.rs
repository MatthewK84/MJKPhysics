//! The published spectra of turbulence, Eqs. (WIND-7) to (WIND-12), as one-sided densities over
//! the frequency an aircraft meets them at. The filters are checked against these.

use core::f64::consts::PI;

/// The form of the turbulence's spectrum.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Spectrum {
    /// Dryden's: rational, so its filters reproduce it exactly.
    Dryden,
    /// Von Kármán's: closer to measured turbulence. Its filters are rational approximations.
    VonKarman,
}

/// Von Kármán's constant that makes the scale length the integral scale.
const KARMAN: f64 = 1.339;

impl Spectrum {
    /// The scale length above 2000 ft, m: 1750 ft for Dryden's spectrum and 2500 ft for von
    /// Kármán's.
    #[must_use]
    pub const fn aloft_m(self) -> f64 {
        match self {
            Self::Dryden => 1750.0 * super::FT_M,
            Self::VonKarman => 2500.0 * super::FT_M,
        }
    }

    /// The density of the gusts along the flight, (m/s)² per rad/s, at `omega_rad_s`, for an
    /// intensity `sigma_m_s` and a time scale `tau_s` = L/V, Eqs. (WIND-7) and (WIND-9).
    #[must_use]
    pub fn along(self, omega_rad_s: f64, sigma_m_s: f64, tau_s: f64) -> f64 {
        let x = omega_rad_s * tau_s;
        let shape = match self {
            Self::Dryden => 1.0 / (1.0 + x * x),
            Self::VonKarman => libm::pow(1.0 + KARMAN * KARMAN * x * x, -5.0 / 6.0),
        };
        sigma_m_s * sigma_m_s * 2.0 * tau_s / PI * shape
    }

    /// The density of the gusts across the flight, as [`Self::along`], Eqs. (WIND-8) and
    /// (WIND-10).
    #[must_use]
    pub fn across(self, omega_rad_s: f64, sigma_m_s: f64, tau_s: f64) -> f64 {
        let x = omega_rad_s * tau_s;
        let shape = match self {
            Self::Dryden => (1.0 + 3.0 * x * x) / ((1.0 + x * x) * (1.0 + x * x)),
            Self::VonKarman => {
                let y = KARMAN * KARMAN * x * x;
                (1.0 + 8.0 / 3.0 * y) / libm::pow(1.0 + y, 11.0 / 6.0)
            }
        };
        sigma_m_s * sigma_m_s * tau_s / PI * shape
    }
}

/// The density of the rolling gusts, (rad/s)² per rad/s, for vertical gusts of intensity
/// `sigma_m_s` and scale `length_m` met at `airspeed_m_s` by a wing of `span_m`, Eq. (WIND-11).
#[must_use]
pub fn roll_rate_density(
    omega_rad_s: f64,
    sigma_m_s: f64,
    length_m: f64,
    airspeed_m_s: f64,
    span_m: f64,
) -> f64 {
    let lag = 4.0 * span_m * omega_rad_s / (PI * airspeed_m_s);
    let level = 0.8 * libm::cbrt(PI * length_m / (4.0 * span_m)) / (length_m * airspeed_m_s);
    sigma_m_s * sigma_m_s * level / (1.0 + lag * lag)
}

/// The density of a pitching or yawing gust, whose velocity has the density `velocity_density`
/// and which the aircraft averages over `averaging_m`: 4b for pitch and 3b for yaw, with b the
/// span, Eq. (WIND-12).
#[must_use]
pub fn rate_density(
    omega_rad_s: f64,
    velocity_density: f64,
    airspeed_m_s: f64,
    averaging_m: f64,
) -> f64 {
    let wave_rad_m = omega_rad_s / airspeed_m_s;
    let lag = averaging_m * wave_rad_m / PI;
    wave_rad_m * wave_rad_m / (1.0 + lag * lag) * velocity_density
}
