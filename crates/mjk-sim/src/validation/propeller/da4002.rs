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
        thrust_coefficient: 0.125931,
        power_coefficient: 0.088432,
    },
    StaticPoint {
        rpm: 1700.0,
        thrust_coefficient: 0.127314,
        power_coefficient: 0.088785,
    },
    StaticPoint {
        rpm: 2053.333,
        thrust_coefficient: 0.129033,
        power_coefficient: 0.087836,
    },
    StaticPoint {
        rpm: 2253.333,
        thrust_coefficient: 0.127408,
        power_coefficient: 0.085943,
    },
    StaticPoint {
        rpm: 2503.333,
        thrust_coefficient: 0.131518,
        power_coefficient: 0.087917,
    },
    StaticPoint {
        rpm: 2746.667,
        thrust_coefficient: 0.130653,
        power_coefficient: 0.086259,
    },
    StaticPoint {
        rpm: 2946.667,
        thrust_coefficient: 0.132682,
        power_coefficient: 0.086557,
    },
    StaticPoint {
        rpm: 3280.0,
        thrust_coefficient: 0.130863,
        power_coefficient: 0.083443,
    },
    StaticPoint {
        rpm: 3526.667,
        thrust_coefficient: 0.132955,
        power_coefficient: 0.083443,
    },
    StaticPoint {
        rpm: 3743.333,
        thrust_coefficient: 0.134311,
        power_coefficient: 0.083174,
    },
    StaticPoint {
        rpm: 3940.0,
        thrust_coefficient: 0.134936,
        power_coefficient: 0.082488,
    },
    StaticPoint {
        rpm: 4213.333,
        thrust_coefficient: 0.136319,
        power_coefficient: 0.079168,
    },
    StaticPoint {
        rpm: 4443.333,
        thrust_coefficient: 0.135364,
        power_coefficient: 0.078,
    },
    StaticPoint {
        rpm: 4676.667,
        thrust_coefficient: 0.138118,
        power_coefficient: 0.079092,
    },
    StaticPoint {
        rpm: 4930.0,
        thrust_coefficient: 0.138094,
        power_coefficient: 0.078738,
    },
    StaticPoint {
        rpm: 5186.667,
        thrust_coefficient: 0.138747,
        power_coefficient: 0.079026,
    },
    StaticPoint {
        rpm: 5430.0,
        thrust_coefficient: 0.139023,
        power_coefficient: 0.079163,
    },
    StaticPoint {
        rpm: 5710.0,
        thrust_coefficient: 0.139617,
        power_coefficient: 0.079595,
    },
    StaticPoint {
        rpm: 5943.333,
        thrust_coefficient: 0.14045,
        power_coefficient: 0.080081,
    },
];

/// The run at 2013 rpm, `da4002_9x6.75_1100md_2013.txt`.
const RUN_2013: [TunnelPoint; 8] = [
    TunnelPoint {
        advance_ratio: 0.315488,
        thrust_coefficient: 0.103248,
        power_coefficient: 0.073956,
    },
    TunnelPoint {
        advance_ratio: 0.392566,
        thrust_coefficient: 0.095053,
        power_coefficient: 0.071617,
    },
    TunnelPoint {
        advance_ratio: 0.465086,
        thrust_coefficient: 0.083917,
        power_coefficient: 0.067243,
    },
    TunnelPoint {
        advance_ratio: 0.543643,
        thrust_coefficient: 0.068049,
        power_coefficient: 0.05968,
    },
    TunnelPoint {
        advance_ratio: 0.642669,
        thrust_coefficient: 0.0469,
        power_coefficient: 0.047706,
    },
    TunnelPoint {
        advance_ratio: 0.688683,
        thrust_coefficient: 0.034373,
        power_coefficient: 0.039326,
    },
    TunnelPoint {
        advance_ratio: 0.779962,
        thrust_coefficient: 0.01405,
        power_coefficient: 0.025041,
    },
    TunnelPoint {
        advance_ratio: 0.894262,
        thrust_coefficient: -0.006909,
        power_coefficient: 0.008631,
    },
];

/// The run at 3030 rpm, `da4002_9x6.75_1101md_3030.txt`.
const RUN_3030: [TunnelPoint; 14] = [
    TunnelPoint {
        advance_ratio: 0.202688,
        thrust_coefficient: 0.116273,
        power_coefficient: 0.077403,
    },
    TunnelPoint {
        advance_ratio: 0.254532,
        thrust_coefficient: 0.111396,
        power_coefficient: 0.074837,
    },
    TunnelPoint {
        advance_ratio: 0.318318,
        thrust_coefficient: 0.104832,
        power_coefficient: 0.072432,
    },
    TunnelPoint {
        advance_ratio: 0.368036,
        thrust_coefficient: 0.0976,
        power_coefficient: 0.069647,
    },
    TunnelPoint {
        advance_ratio: 0.417834,
        thrust_coefficient: 0.091369,
        power_coefficient: 0.067753,
    },
    TunnelPoint {
        advance_ratio: 0.46538,
        thrust_coefficient: 0.083231,
        power_coefficient: 0.064561,
    },
    TunnelPoint {
        advance_ratio: 0.51825,
        thrust_coefficient: 0.073491,
        power_coefficient: 0.060397,
    },
    TunnelPoint {
        advance_ratio: 0.565931,
        thrust_coefficient: 0.065815,
        power_coefficient: 0.057236,
    },
    TunnelPoint {
        advance_ratio: 0.635838,
        thrust_coefficient: 0.053303,
        power_coefficient: 0.051087,
    },
    TunnelPoint {
        advance_ratio: 0.682688,
        thrust_coefficient: 0.042818,
        power_coefficient: 0.044609,
    },
    TunnelPoint {
        advance_ratio: 0.734338,
        thrust_coefficient: 0.030541,
        power_coefficient: 0.036364,
    },
    TunnelPoint {
        advance_ratio: 0.787576,
        thrust_coefficient: 0.018225,
        power_coefficient: 0.02766,
    },
    TunnelPoint {
        advance_ratio: 0.836754,
        thrust_coefficient: 0.005563,
        power_coefficient: 0.017716,
    },
    TunnelPoint {
        advance_ratio: 0.887498,
        thrust_coefficient: -0.004863,
        power_coefficient: 0.008957,
    },
];

/// The run at 4049 rpm, `da4002_9x6.75_1103rd_4049.txt`.
const RUN_4049: [TunnelPoint; 6] = [
    TunnelPoint {
        advance_ratio: 0.660673,
        thrust_coefficient: 0.047624,
        power_coefficient: 0.04693,
    },
    TunnelPoint {
        advance_ratio: 0.705412,
        thrust_coefficient: 0.040267,
        power_coefficient: 0.042808,
    },
    TunnelPoint {
        advance_ratio: 0.746229,
        thrust_coefficient: 0.031661,
        power_coefficient: 0.037144,
    },
    TunnelPoint {
        advance_ratio: 0.788221,
        thrust_coefficient: 0.022344,
        power_coefficient: 0.030502,
    },
    TunnelPoint {
        advance_ratio: 0.825365,
        thrust_coefficient: 0.012597,
        power_coefficient: 0.022874,
    },
    TunnelPoint {
        advance_ratio: 0.865364,
        thrust_coefficient: 0.003434,
        power_coefficient: 0.015445,
    },
];

/// The run at 4054 rpm, `da4002_9x6.75_1102rd_4054.txt`.
const RUN_4054: [TunnelPoint; 17] = [
    TunnelPoint {
        advance_ratio: 0.151501,
        thrust_coefficient: 0.123138,
        power_coefficient: 0.074794,
    },
    TunnelPoint {
        advance_ratio: 0.191256,
        thrust_coefficient: 0.119479,
        power_coefficient: 0.074956,
    },
    TunnelPoint {
        advance_ratio: 0.232175,
        thrust_coefficient: 0.116798,
        power_coefficient: 0.074264,
    },
    TunnelPoint {
        advance_ratio: 0.269752,
        thrust_coefficient: 0.112796,
        power_coefficient: 0.072859,
    },
    TunnelPoint {
        advance_ratio: 0.30704,
        thrust_coefficient: 0.107361,
        power_coefficient: 0.071121,
    },
    TunnelPoint {
        advance_ratio: 0.34666,
        thrust_coefficient: 0.10326,
        power_coefficient: 0.070301,
    },
    TunnelPoint {
        advance_ratio: 0.387705,
        thrust_coefficient: 0.0966,
        power_coefficient: 0.068196,
    },
    TunnelPoint {
        advance_ratio: 0.426859,
        thrust_coefficient: 0.091014,
        power_coefficient: 0.066546,
    },
    TunnelPoint {
        advance_ratio: 0.465805,
        thrust_coefficient: 0.085481,
        power_coefficient: 0.064837,
    },
    TunnelPoint {
        advance_ratio: 0.50786,
        thrust_coefficient: 0.077791,
        power_coefficient: 0.061803,
    },
    TunnelPoint {
        advance_ratio: 0.547924,
        thrust_coefficient: 0.070923,
        power_coefficient: 0.058943,
    },
    TunnelPoint {
        advance_ratio: 0.589943,
        thrust_coefficient: 0.062089,
        power_coefficient: 0.054657,
    },
    TunnelPoint {
        advance_ratio: 0.625818,
        thrust_coefficient: 0.056236,
        power_coefficient: 0.051932,
    },
    TunnelPoint {
        advance_ratio: 0.665307,
        thrust_coefficient: 0.047958,
        power_coefficient: 0.047361,
    },
    TunnelPoint {
        advance_ratio: 0.702598,
        thrust_coefficient: 0.039769,
        power_coefficient: 0.042256,
    },
    TunnelPoint {
        advance_ratio: 0.749396,
        thrust_coefficient: 0.030508,
        power_coefficient: 0.036304,
    },
    TunnelPoint {
        advance_ratio: 0.785937,
        thrust_coefficient: 0.022348,
        power_coefficient: 0.030356,
    },
];

/// The run at 5028 rpm, `da4002_9x6.75_1104rd_5028.txt`.
const RUN_5028: [TunnelPoint; 17] = [
    TunnelPoint {
        advance_ratio: 0.123969,
        thrust_coefficient: 0.130239,
        power_coefficient: 0.076611,
    },
    TunnelPoint {
        advance_ratio: 0.155062,
        thrust_coefficient: 0.127207,
        power_coefficient: 0.075522,
    },
    TunnelPoint {
        advance_ratio: 0.186357,
        thrust_coefficient: 0.12494,
        power_coefficient: 0.074664,
    },
    TunnelPoint {
        advance_ratio: 0.218201,
        thrust_coefficient: 0.122901,
        power_coefficient: 0.074731,
    },
    TunnelPoint {
        advance_ratio: 0.250515,
        thrust_coefficient: 0.119574,
        power_coefficient: 0.074178,
    },
    TunnelPoint {
        advance_ratio: 0.281467,
        thrust_coefficient: 0.115206,
        power_coefficient: 0.073309,
    },
    TunnelPoint {
        advance_ratio: 0.312083,
        thrust_coefficient: 0.111528,
        power_coefficient: 0.07277,
    },
    TunnelPoint {
        advance_ratio: 0.343845,
        thrust_coefficient: 0.106872,
        power_coefficient: 0.07161,
    },
    TunnelPoint {
        advance_ratio: 0.374369,
        thrust_coefficient: 0.102531,
        power_coefficient: 0.070558,
    },
    TunnelPoint {
        advance_ratio: 0.404401,
        thrust_coefficient: 0.098328,
        power_coefficient: 0.069457,
    },
    TunnelPoint {
        advance_ratio: 0.436725,
        thrust_coefficient: 0.093013,
        power_coefficient: 0.067796,
    },
    TunnelPoint {
        advance_ratio: 0.468579,
        thrust_coefficient: 0.088433,
        power_coefficient: 0.066534,
    },
    TunnelPoint {
        advance_ratio: 0.500784,
        thrust_coefficient: 0.082563,
        power_coefficient: 0.064268,
    },
    TunnelPoint {
        advance_ratio: 0.531197,
        thrust_coefficient: 0.076371,
        power_coefficient: 0.061482,
    },
    TunnelPoint {
        advance_ratio: 0.565824,
        thrust_coefficient: 0.071175,
        power_coefficient: 0.059543,
    },
    TunnelPoint {
        advance_ratio: 0.593765,
        thrust_coefficient: 0.063821,
        power_coefficient: 0.055666,
    },
    TunnelPoint {
        advance_ratio: 0.625372,
        thrust_coefficient: 0.057435,
        power_coefficient: 0.052418,
    },
];

/// The run at 5064 rpm, `da4002_9x6.75_1105rd_5064.txt`.
const RUN_5064: [TunnelPoint; 13] = [
    TunnelPoint {
        advance_ratio: 0.530584,
        thrust_coefficient: 0.077156,
        power_coefficient: 0.062018,
    },
    TunnelPoint {
        advance_ratio: 0.564462,
        thrust_coefficient: 0.070439,
        power_coefficient: 0.059045,
    },
    TunnelPoint {
        advance_ratio: 0.596597,
        thrust_coefficient: 0.064012,
        power_coefficient: 0.055967,
    },
    TunnelPoint {
        advance_ratio: 0.626289,
        thrust_coefficient: 0.058029,
        power_coefficient: 0.052999,
    },
    TunnelPoint {
        advance_ratio: 0.659234,
        thrust_coefficient: 0.052166,
        power_coefficient: 0.049923,
    },
    TunnelPoint {
        advance_ratio: 0.689432,
        thrust_coefficient: 0.04515,
        power_coefficient: 0.045885,
    },
    TunnelPoint {
        advance_ratio: 0.721506,
        thrust_coefficient: 0.038378,
        power_coefficient: 0.041691,
    },
    TunnelPoint {
        advance_ratio: 0.751023,
        thrust_coefficient: 0.032477,
        power_coefficient: 0.038005,
    },
    TunnelPoint {
        advance_ratio: 0.783654,
        thrust_coefficient: 0.025451,
        power_coefficient: 0.032932,
    },
    TunnelPoint {
        advance_ratio: 0.810712,
        thrust_coefficient: 0.019905,
        power_coefficient: 0.02884,
    },
    TunnelPoint {
        advance_ratio: 0.847761,
        thrust_coefficient: 0.010939,
        power_coefficient: 0.021637,
    },
    TunnelPoint {
        advance_ratio: 0.876248,
        thrust_coefficient: 0.003606,
        power_coefficient: 0.015514,
    },
    TunnelPoint {
        advance_ratio: 0.914534,
        thrust_coefficient: -0.005644,
        power_coefficient: 0.007598,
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
