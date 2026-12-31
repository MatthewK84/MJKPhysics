//! UIUC's own propeller, the DA4002 9×6.75, as Deters, Ananda and Selig (2014) measured it, from the
//! UIUC Propeller Data Site, volume 2 ([#102](https://github.com/MatthewK84/MJKPhysics/issues/102)):
//! its geometry as designed and as measured on the printed blades, its static thrust and power
//! coefficients against speed, and every wind-tunnel run with two blades at its design pitch.
//! Values are as published in the site's data files, named beside each table.
//!
//! The blade has one published section, the SDA1075, all along except near the hub, so nothing about
//! its working part is guessed. UIUC tested the same blades at other pitches too; 9×6.75 is the pitch
//! they were designed for.

use super::uiuc::{Run, StaticPoint, TunnelPoint};

/// Diameter, m: 9 inches.
pub const DIAMETER_M: f64 = 0.2286;

/// Number of blades.
pub const BLADES: u32 = 2;

/// The printed blades as measured, `da4002_9x6.75_geom.txt`: radius ratio `r/R`, chord ratio `c/R`
/// and twist in degrees.
pub const GEOMETRY: [(f64, f64, f64); 18] = [
    (0.15, 0.1198, 42.481),
    (0.20, 0.1128, 44.647),
    (0.25, 0.1436, 41.154),
    (0.30, 0.1689, 37.475),
    (0.35, 0.1775, 34.027),
    (0.40, 0.1782, 30.549),
    (0.45, 0.1773, 27.875),
    (0.50, 0.1782, 25.831),
    (0.55, 0.1790, 23.996),
    (0.60, 0.1787, 22.396),
    (0.65, 0.1787, 21.009),
    (0.70, 0.1786, 19.814),
    (0.75, 0.1785, 18.786),
    (0.80, 0.1790, 17.957),
    (0.85, 0.1792, 17.245),
    (0.90, 0.1792, 16.657),
    (0.95, 0.1692, 13.973),
    (1.00, 0.0154, 2.117),
];

/// The blades as designed, `da4002_geom.txt`, from their inmost station: the same columns.
pub const DESIGN: [(f64, f64, f64); 15] = [
    (0.30, 0.1800, 38.512),
    (0.35, 0.1800, 34.298),
    (0.40, 0.1800, 30.830),
    (0.45, 0.1800, 27.947),
    (0.50, 0.1800, 25.523),
    (0.55, 0.1800, 23.464),
    (0.60, 0.1800, 21.697),
    (0.65, 0.1800, 20.167),
    (0.70, 0.1800, 18.832),
    (0.75, 0.1800, 17.657),
    (0.80, 0.1800, 16.616),
    (0.85, 0.1800, 15.688),
    (0.90, 0.1800, 14.856),
    (0.95, 0.1800, 14.106),
    (1.00, 0.1800, 13.427),
];

/// Static performance, `da4002_9x6.75_static_1107rd.txt`.
pub const STATIC: [StaticPoint; 19] = [
    StaticPoint {
        rpm: 1546.667,
        thrust_coefficient: 0.125_931,
        power_coefficient: 0.088_432,
    },
    StaticPoint {
        rpm: 1700.0,
        thrust_coefficient: 0.127_314,
        power_coefficient: 0.088_785,
    },
    StaticPoint {
        rpm: 2053.333,
        thrust_coefficient: 0.129_033,
        power_coefficient: 0.087_836,
    },
    StaticPoint {
        rpm: 2253.333,
        thrust_coefficient: 0.127_408,
        power_coefficient: 0.085_943,
    },
    StaticPoint {
        rpm: 2503.333,
        thrust_coefficient: 0.131_518,
        power_coefficient: 0.087_917,
    },
    StaticPoint {
        rpm: 2746.667,
        thrust_coefficient: 0.130_653,
        power_coefficient: 0.086_259,
    },
    StaticPoint {
        rpm: 2946.667,
        thrust_coefficient: 0.132_682,
        power_coefficient: 0.086_557,
    },
    StaticPoint {
        rpm: 3280.0,
        thrust_coefficient: 0.130_863,
        power_coefficient: 0.083_443,
    },
    StaticPoint {
        rpm: 3526.667,
        thrust_coefficient: 0.132_955,
        power_coefficient: 0.083_443,
    },
    StaticPoint {
        rpm: 3743.333,
        thrust_coefficient: 0.134_311,
        power_coefficient: 0.083_174,
    },
    StaticPoint {
        rpm: 3940.0,
        thrust_coefficient: 0.134_936,
        power_coefficient: 0.082_488,
    },
    StaticPoint {
        rpm: 4213.333,
        thrust_coefficient: 0.136_319,
        power_coefficient: 0.079_168,
    },
    StaticPoint {
        rpm: 4443.333,
        thrust_coefficient: 0.135_364,
        power_coefficient: 0.078,
    },
    StaticPoint {
        rpm: 4676.667,
        thrust_coefficient: 0.138_118,
        power_coefficient: 0.079_092,
    },
    StaticPoint {
        rpm: 4930.0,
        thrust_coefficient: 0.138_094,
        power_coefficient: 0.078_738,
    },
    StaticPoint {
        rpm: 5186.667,
        thrust_coefficient: 0.138_747,
        power_coefficient: 0.079_026,
    },
    StaticPoint {
        rpm: 5430.0,
        thrust_coefficient: 0.139_023,
        power_coefficient: 0.079_163,
    },
    StaticPoint {
        rpm: 5710.0,
        thrust_coefficient: 0.139_617,
        power_coefficient: 0.079_595,
    },
    StaticPoint {
        rpm: 5943.333,
        thrust_coefficient: 0.14045,
        power_coefficient: 0.080_081,
    },
];

/// The run at 2013 rpm, `da4002_9x6.75_1100md_2013.txt`.
const RUN_2013: [TunnelPoint; 8] = [
    TunnelPoint {
        advance_ratio: 0.315_488,
        thrust_coefficient: 0.103_248,
        power_coefficient: 0.073_956,
    },
    TunnelPoint {
        advance_ratio: 0.392_566,
        thrust_coefficient: 0.095_053,
        power_coefficient: 0.071_617,
    },
    TunnelPoint {
        advance_ratio: 0.465_086,
        thrust_coefficient: 0.083_917,
        power_coefficient: 0.067_243,
    },
    TunnelPoint {
        advance_ratio: 0.543_643,
        thrust_coefficient: 0.068_049,
        power_coefficient: 0.05968,
    },
    TunnelPoint {
        advance_ratio: 0.642_669,
        thrust_coefficient: 0.0469,
        power_coefficient: 0.047_706,
    },
    TunnelPoint {
        advance_ratio: 0.688_683,
        thrust_coefficient: 0.034_373,
        power_coefficient: 0.039_326,
    },
    TunnelPoint {
        advance_ratio: 0.779_962,
        thrust_coefficient: 0.01405,
        power_coefficient: 0.025_041,
    },
    TunnelPoint {
        advance_ratio: 0.894_262,
        thrust_coefficient: -0.006_909,
        power_coefficient: 0.008_631,
    },
];

/// The run at 3030 rpm, `da4002_9x6.75_1101md_3030.txt`.
const RUN_3030: [TunnelPoint; 14] = [
    TunnelPoint {
        advance_ratio: 0.202_688,
        thrust_coefficient: 0.116_273,
        power_coefficient: 0.077_403,
    },
    TunnelPoint {
        advance_ratio: 0.254_532,
        thrust_coefficient: 0.111_396,
        power_coefficient: 0.074_837,
    },
    TunnelPoint {
        advance_ratio: 0.318_318,
        thrust_coefficient: 0.104_832,
        power_coefficient: 0.072_432,
    },
    TunnelPoint {
        advance_ratio: 0.368_036,
        thrust_coefficient: 0.0976,
        power_coefficient: 0.069_647,
    },
    TunnelPoint {
        advance_ratio: 0.417_834,
        thrust_coefficient: 0.091_369,
        power_coefficient: 0.067_753,
    },
    TunnelPoint {
        advance_ratio: 0.46538,
        thrust_coefficient: 0.083_231,
        power_coefficient: 0.064_561,
    },
    TunnelPoint {
        advance_ratio: 0.51825,
        thrust_coefficient: 0.073_491,
        power_coefficient: 0.060_397,
    },
    TunnelPoint {
        advance_ratio: 0.565_931,
        thrust_coefficient: 0.065_815,
        power_coefficient: 0.057_236,
    },
    TunnelPoint {
        advance_ratio: 0.635_838,
        thrust_coefficient: 0.053_303,
        power_coefficient: 0.051_087,
    },
    TunnelPoint {
        advance_ratio: 0.682_688,
        thrust_coefficient: 0.042_818,
        power_coefficient: 0.044_609,
    },
    TunnelPoint {
        advance_ratio: 0.734_338,
        thrust_coefficient: 0.030_541,
        power_coefficient: 0.036_364,
    },
    TunnelPoint {
        advance_ratio: 0.787_576,
        thrust_coefficient: 0.018_225,
        power_coefficient: 0.02766,
    },
    TunnelPoint {
        advance_ratio: 0.836_754,
        thrust_coefficient: 0.005_563,
        power_coefficient: 0.017_716,
    },
    TunnelPoint {
        advance_ratio: 0.887_498,
        thrust_coefficient: -0.004_863,
        power_coefficient: 0.008_957,
    },
];

/// The run at 4049 rpm, `da4002_9x6.75_1103rd_4049.txt`.
const RUN_4049: [TunnelPoint; 6] = [
    TunnelPoint {
        advance_ratio: 0.660_673,
        thrust_coefficient: 0.047_624,
        power_coefficient: 0.04693,
    },
    TunnelPoint {
        advance_ratio: 0.705_412,
        thrust_coefficient: 0.040_267,
        power_coefficient: 0.042_808,
    },
    TunnelPoint {
        advance_ratio: 0.746_229,
        thrust_coefficient: 0.031_661,
        power_coefficient: 0.037_144,
    },
    TunnelPoint {
        advance_ratio: 0.788_221,
        thrust_coefficient: 0.022_344,
        power_coefficient: 0.030_502,
    },
    TunnelPoint {
        advance_ratio: 0.825_365,
        thrust_coefficient: 0.012_597,
        power_coefficient: 0.022_874,
    },
    TunnelPoint {
        advance_ratio: 0.865_364,
        thrust_coefficient: 0.003_434,
        power_coefficient: 0.015_445,
    },
];

/// The run at 4054 rpm, `da4002_9x6.75_1102rd_4054.txt`.
const RUN_4054: [TunnelPoint; 17] = [
    TunnelPoint {
        advance_ratio: 0.151_501,
        thrust_coefficient: 0.123_138,
        power_coefficient: 0.074_794,
    },
    TunnelPoint {
        advance_ratio: 0.191_256,
        thrust_coefficient: 0.119_479,
        power_coefficient: 0.074_956,
    },
    TunnelPoint {
        advance_ratio: 0.232_175,
        thrust_coefficient: 0.116_798,
        power_coefficient: 0.074_264,
    },
    TunnelPoint {
        advance_ratio: 0.269_752,
        thrust_coefficient: 0.112_796,
        power_coefficient: 0.072_859,
    },
    TunnelPoint {
        advance_ratio: 0.30704,
        thrust_coefficient: 0.107_361,
        power_coefficient: 0.071_121,
    },
    TunnelPoint {
        advance_ratio: 0.34666,
        thrust_coefficient: 0.10326,
        power_coefficient: 0.070_301,
    },
    TunnelPoint {
        advance_ratio: 0.387_705,
        thrust_coefficient: 0.0966,
        power_coefficient: 0.068_196,
    },
    TunnelPoint {
        advance_ratio: 0.426_859,
        thrust_coefficient: 0.091_014,
        power_coefficient: 0.066_546,
    },
    TunnelPoint {
        advance_ratio: 0.465_805,
        thrust_coefficient: 0.085_481,
        power_coefficient: 0.064_837,
    },
    TunnelPoint {
        advance_ratio: 0.50786,
        thrust_coefficient: 0.077_791,
        power_coefficient: 0.061_803,
    },
    TunnelPoint {
        advance_ratio: 0.547_924,
        thrust_coefficient: 0.070_923,
        power_coefficient: 0.058_943,
    },
    TunnelPoint {
        advance_ratio: 0.589_943,
        thrust_coefficient: 0.062_089,
        power_coefficient: 0.054_657,
    },
    TunnelPoint {
        advance_ratio: 0.625_818,
        thrust_coefficient: 0.056_236,
        power_coefficient: 0.051_932,
    },
    TunnelPoint {
        advance_ratio: 0.665_307,
        thrust_coefficient: 0.047_958,
        power_coefficient: 0.047_361,
    },
    TunnelPoint {
        advance_ratio: 0.702_598,
        thrust_coefficient: 0.039_769,
        power_coefficient: 0.042_256,
    },
    TunnelPoint {
        advance_ratio: 0.749_396,
        thrust_coefficient: 0.030_508,
        power_coefficient: 0.036_304,
    },
    TunnelPoint {
        advance_ratio: 0.785_937,
        thrust_coefficient: 0.022_348,
        power_coefficient: 0.030_356,
    },
];

/// The run at 5028 rpm, `da4002_9x6.75_1104rd_5028.txt`.
const RUN_5028: [TunnelPoint; 17] = [
    TunnelPoint {
        advance_ratio: 0.123_969,
        thrust_coefficient: 0.130_239,
        power_coefficient: 0.076_611,
    },
    TunnelPoint {
        advance_ratio: 0.155_062,
        thrust_coefficient: 0.127_207,
        power_coefficient: 0.075_522,
    },
    TunnelPoint {
        advance_ratio: 0.186_357,
        thrust_coefficient: 0.12494,
        power_coefficient: 0.074_664,
    },
    TunnelPoint {
        advance_ratio: 0.218_201,
        thrust_coefficient: 0.122_901,
        power_coefficient: 0.074_731,
    },
    TunnelPoint {
        advance_ratio: 0.250_515,
        thrust_coefficient: 0.119_574,
        power_coefficient: 0.074_178,
    },
    TunnelPoint {
        advance_ratio: 0.281_467,
        thrust_coefficient: 0.115_206,
        power_coefficient: 0.073_309,
    },
    TunnelPoint {
        advance_ratio: 0.312_083,
        thrust_coefficient: 0.111_528,
        power_coefficient: 0.07277,
    },
    TunnelPoint {
        advance_ratio: 0.343_845,
        thrust_coefficient: 0.106_872,
        power_coefficient: 0.07161,
    },
    TunnelPoint {
        advance_ratio: 0.374_369,
        thrust_coefficient: 0.102_531,
        power_coefficient: 0.070_558,
    },
    TunnelPoint {
        advance_ratio: 0.404_401,
        thrust_coefficient: 0.098_328,
        power_coefficient: 0.069_457,
    },
    TunnelPoint {
        advance_ratio: 0.436_725,
        thrust_coefficient: 0.093_013,
        power_coefficient: 0.067_796,
    },
    TunnelPoint {
        advance_ratio: 0.468_579,
        thrust_coefficient: 0.088_433,
        power_coefficient: 0.066_534,
    },
    TunnelPoint {
        advance_ratio: 0.500_784,
        thrust_coefficient: 0.082_563,
        power_coefficient: 0.064_268,
    },
    TunnelPoint {
        advance_ratio: 0.531_197,
        thrust_coefficient: 0.076_371,
        power_coefficient: 0.061_482,
    },
    TunnelPoint {
        advance_ratio: 0.565_824,
        thrust_coefficient: 0.071_175,
        power_coefficient: 0.059_543,
    },
    TunnelPoint {
        advance_ratio: 0.593_765,
        thrust_coefficient: 0.063_821,
        power_coefficient: 0.055_666,
    },
    TunnelPoint {
        advance_ratio: 0.625_372,
        thrust_coefficient: 0.057_435,
        power_coefficient: 0.052_418,
    },
];

/// The run at 5064 rpm, `da4002_9x6.75_1105rd_5064.txt`.
const RUN_5064: [TunnelPoint; 13] = [
    TunnelPoint {
        advance_ratio: 0.530_584,
        thrust_coefficient: 0.077_156,
        power_coefficient: 0.062_018,
    },
    TunnelPoint {
        advance_ratio: 0.564_462,
        thrust_coefficient: 0.070_439,
        power_coefficient: 0.059_045,
    },
    TunnelPoint {
        advance_ratio: 0.596_597,
        thrust_coefficient: 0.064_012,
        power_coefficient: 0.055_967,
    },
    TunnelPoint {
        advance_ratio: 0.626_289,
        thrust_coefficient: 0.058_029,
        power_coefficient: 0.052_999,
    },
    TunnelPoint {
        advance_ratio: 0.659_234,
        thrust_coefficient: 0.052_166,
        power_coefficient: 0.049_923,
    },
    TunnelPoint {
        advance_ratio: 0.689_432,
        thrust_coefficient: 0.04515,
        power_coefficient: 0.045_885,
    },
    TunnelPoint {
        advance_ratio: 0.721_506,
        thrust_coefficient: 0.038_378,
        power_coefficient: 0.041_691,
    },
    TunnelPoint {
        advance_ratio: 0.751_023,
        thrust_coefficient: 0.032_477,
        power_coefficient: 0.038_005,
    },
    TunnelPoint {
        advance_ratio: 0.783_654,
        thrust_coefficient: 0.025_451,
        power_coefficient: 0.032_932,
    },
    TunnelPoint {
        advance_ratio: 0.810_712,
        thrust_coefficient: 0.019_905,
        power_coefficient: 0.02884,
    },
    TunnelPoint {
        advance_ratio: 0.847_761,
        thrust_coefficient: 0.010_939,
        power_coefficient: 0.021_637,
    },
    TunnelPoint {
        advance_ratio: 0.876_248,
        thrust_coefficient: 0.003_606,
        power_coefficient: 0.015_514,
    },
    TunnelPoint {
        advance_ratio: 0.914_534,
        thrust_coefficient: -0.005_644,
        power_coefficient: 0.007_598,
    },
];

/// Every wind-tunnel run at this pitch, in rising speed.
pub const RUNS: [Run; 6] = [
    Run {
        rpm: 2013.0,
        file: "da4002_9x6.75_1100md_2013.txt",
        points: &RUN_2013,
    },
    Run {
        rpm: 3030.0,
        file: "da4002_9x6.75_1101md_3030.txt",
        points: &RUN_3030,
    },
    Run {
        rpm: 4049.0,
        file: "da4002_9x6.75_1103rd_4049.txt",
        points: &RUN_4049,
    },
    Run {
        rpm: 4054.0,
        file: "da4002_9x6.75_1102rd_4054.txt",
        points: &RUN_4054,
    },
    Run {
        rpm: 5028.0,
        file: "da4002_9x6.75_1104rd_5028.txt",
        points: &RUN_5028,
    },
    Run {
        rpm: 5064.0,
        file: "da4002_9x6.75_1105rd_5064.txt",
        points: &RUN_5064,
    },
];
