//! How large and how strong the turbulence is at a height, Eqs. (WIND-4) to (WIND-6).

/// One foot, m. The specification's height formulas take feet.
pub const FT_M: f64 = 0.3048;

/// The lowest height of the specification's low-altitude model, m: 10 ft.
pub const MIN_HEIGHT_M: f64 = 10.0 * FT_M;

/// The height up to which the intensities follow the specification, m: 1000 ft.
pub const MAX_HEIGHT_M: f64 = LOW_FT * FT_M;

/// The top of the low-altitude model, ft.
const LOW_FT: f64 = 1000.0;

/// The bottom of the high-altitude model, ft.
const HIGH_FT: f64 = 2000.0;

/// The scale lengths and intensities of turbulence at one height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scales {
    /// The scale length of the gusts along and across the wind, m.
    pub horizontal_m: f64,
    /// The scale length of the vertical gusts, m.
    pub vertical_m: f64,
    /// The intensity (standard deviation) along and across the wind, m/s.
    pub horizontal_m_s: f64,
    /// The intensity of the vertical gusts, m/s.
    pub vertical_m_s: f64,
}

impl Scales {
    /// The scales at `height_m` above the ground in a wind of `w20_m_s` at 20 ft, with scale
    /// lengths of `aloft_m` above 2000 ft.
    ///
    /// Below [`MIN_HEIGHT_M`] the values are those at that height. Above [`MAX_HEIGHT_M`] the
    /// intensities stay at that height's, and the lengths go in a straight line to `aloft_m`.
    #[must_use]
    pub fn at(height_m: f64, w20_m_s: f64, aloft_m: f64) -> Self {
        let height_ft = height_m.max(MIN_HEIGHT_M) / FT_M;
        let low_ft = height_ft.min(LOW_FT);
        // Eqs. (WIND-4) and (WIND-5): one at 1000 ft, where the turbulence becomes isotropic.
        let shape = 0.177 + 0.000_823 * low_ft;
        let along_m = low_ft / libm::pow(shape, 1.2) * FT_M;
        let vertical_m_s = 0.1 * w20_m_s;
        // Eq. (WIND-6).
        let aloft = ((height_ft - LOW_FT) / (HIGH_FT - LOW_FT)).clamp(0.0, 1.0);
        let toward_aloft = |low_m: f64| low_m + aloft * (aloft_m - low_m);
        Self {
            horizontal_m: toward_aloft(along_m),
            vertical_m: toward_aloft(low_ft * FT_M),
            horizontal_m_s: vertical_m_s / libm::pow(shape, 0.4),
            vertical_m_s,
        }
    }
}
