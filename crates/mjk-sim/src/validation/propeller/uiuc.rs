//! The APC Slow Flyer 10×4.7 as measured by Brandt and Selig (2011), from the UIUC Propeller
//! Data Site, volume 1 ([#21](https://github.com/MatthewK84/MJKPhysics/issues/21)): its geometry,
//! its static thrust and power coefficients against speed, and four wind-tunnel runs at fixed
//! speed. Values are as published in the site's data files, named beside each table.

/// One wind-tunnel point: advance ratio `J`, `C_T` and `C_P`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TunnelPoint {
    /// Advance ratio.
    pub advance_ratio: f64,
    /// Thrust coefficient.
    pub thrust_coefficient: f64,
    /// Power coefficient.
    pub power_coefficient: f64,
}

/// One static point: speed in rpm, `C_T` and `C_P`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticPoint {
    /// Speed, rpm.
    pub rpm: f64,
    /// Thrust coefficient.
    pub thrust_coefficient: f64,
    /// Power coefficient.
    pub power_coefficient: f64,
}

/// A wind-tunnel run at one speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    /// Speed, rpm, as the file name gives it.
    pub rpm: f64,
    /// The site's data file.
    pub file: &'static str,
    /// The points, in rising advance ratio.
    pub points: &'static [TunnelPoint],
}

/// Diameter, m: 10 inches.
pub const DIAMETER_M: f64 = 0.254;

/// Blades.
pub const BLADES: u32 = 2;

/// Geometry, `apcsf_10x4.7_geom.txt`: r/R, c/R and the twist β in degrees.
pub const GEOMETRY: [(f64, f64, f64); 18] = [
    (0.15, 0.109, 21.11),
    (0.20, 0.132, 23.90),
    (0.25, 0.156, 24.65),
    (0.30, 0.176, 24.11),
    (0.35, 0.193, 22.78),
    (0.40, 0.206, 21.01),
    (0.45, 0.216, 19.00),
    (0.50, 0.223, 17.06),
    (0.55, 0.226, 15.33),
    (0.60, 0.225, 13.82),
    (0.65, 0.219, 12.51),
    (0.70, 0.210, 11.36),
    (0.75, 0.197, 10.27),
    (0.80, 0.179, 9.32),
    (0.85, 0.157, 8.36),
    (0.90, 0.130, 7.27),
    (0.95, 0.087, 6.15),
    (1.00, 0.042, 5.04),
];

/// Static performance, `apcsf_10x4.7_static_kt0835.txt`.
pub const STATIC: [StaticPoint; 16] = [
    StaticPoint {
        rpm: 2377.0,
        thrust_coefficient: 0.1059,
        power_coefficient: 0.0431,
    },
    StaticPoint {
        rpm: 2676.0,
        thrust_coefficient: 0.1079,
        power_coefficient: 0.0437,
    },
    StaticPoint {
        rpm: 2947.0,
        thrust_coefficient: 0.1079,
        power_coefficient: 0.0437,
    },
    StaticPoint {
        rpm: 3234.0,
        thrust_coefficient: 0.1104,
        power_coefficient: 0.0444,
    },
    StaticPoint {
        rpm: 3494.0,
        thrust_coefficient: 0.1117,
        power_coefficient: 0.0450,
    },
    StaticPoint {
        rpm: 3762.0,
        thrust_coefficient: 0.1143,
        power_coefficient: 0.0460,
    },
    StaticPoint {
        rpm: 4029.0,
        thrust_coefficient: 0.1158,
        power_coefficient: 0.0466,
    },
    StaticPoint {
        rpm: 4319.0,
        thrust_coefficient: 0.1177,
        power_coefficient: 0.0474,
    },
    StaticPoint {
        rpm: 4590.0,
        thrust_coefficient: 0.1200,
        power_coefficient: 0.0484,
    },
    StaticPoint {
        rpm: 4880.0,
        thrust_coefficient: 0.1223,
        power_coefficient: 0.0494,
    },
    StaticPoint {
        rpm: 5147.0,
        thrust_coefficient: 0.1237,
        power_coefficient: 0.0500,
    },
    StaticPoint {
        rpm: 5417.0,
        thrust_coefficient: 0.1252,
        power_coefficient: 0.0508,
    },
    StaticPoint {
        rpm: 5715.0,
        thrust_coefficient: 0.1263,
        power_coefficient: 0.0513,
    },
    StaticPoint {
        rpm: 5960.0,
        thrust_coefficient: 0.1278,
        power_coefficient: 0.0520,
    },
    StaticPoint {
        rpm: 6226.0,
        thrust_coefficient: 0.1286,
        power_coefficient: 0.0524,
    },
    StaticPoint {
        rpm: 6528.0,
        thrust_coefficient: 0.1299,
        power_coefficient: 0.0531,
    },
];

/// The run at 4014 rpm, `apcsf_10x4.7_kt0836_4014.txt`.
const RUN_4014: [TunnelPoint; 17] = [
    TunnelPoint {
        advance_ratio: 0.142,
        thrust_coefficient: 0.0994,
        power_coefficient: 0.0451,
    },
    TunnelPoint {
        advance_ratio: 0.177,
        thrust_coefficient: 0.0944,
        power_coefficient: 0.0446,
    },
    TunnelPoint {
        advance_ratio: 0.216,
        thrust_coefficient: 0.0885,
        power_coefficient: 0.0436,
    },
    TunnelPoint {
        advance_ratio: 0.255,
        thrust_coefficient: 0.0829,
        power_coefficient: 0.0427,
    },
    TunnelPoint {
        advance_ratio: 0.289,
        thrust_coefficient: 0.0770,
        power_coefficient: 0.0414,
    },
    TunnelPoint {
        advance_ratio: 0.325,
        thrust_coefficient: 0.0719,
        power_coefficient: 0.0407,
    },
    TunnelPoint {
        advance_ratio: 0.361,
        thrust_coefficient: 0.0652,
        power_coefficient: 0.0392,
    },
    TunnelPoint {
        advance_ratio: 0.399,
        thrust_coefficient: 0.0582,
        power_coefficient: 0.0375,
    },
    TunnelPoint {
        advance_ratio: 0.438,
        thrust_coefficient: 0.0502,
        power_coefficient: 0.0352,
    },
    TunnelPoint {
        advance_ratio: 0.468,
        thrust_coefficient: 0.0441,
        power_coefficient: 0.0335,
    },
    TunnelPoint {
        advance_ratio: 0.510,
        thrust_coefficient: 0.0343,
        power_coefficient: 0.0308,
    },
    TunnelPoint {
        advance_ratio: 0.534,
        thrust_coefficient: 0.0288,
        power_coefficient: 0.0292,
    },
    TunnelPoint {
        advance_ratio: 0.577,
        thrust_coefficient: 0.0178,
        power_coefficient: 0.0258,
    },
    TunnelPoint {
        advance_ratio: 0.612,
        thrust_coefficient: 0.0083,
        power_coefficient: 0.0228,
    },
    TunnelPoint {
        advance_ratio: 0.647,
        thrust_coefficient: -0.0011,
        power_coefficient: 0.0199,
    },
    TunnelPoint {
        advance_ratio: 0.685,
        thrust_coefficient: -0.0122,
        power_coefficient: 0.0162,
    },
    TunnelPoint {
        advance_ratio: 0.719,
        thrust_coefficient: -0.0218,
        power_coefficient: 0.0130,
    },
];

/// The run at 5018 rpm, `apcsf_10x4.7_kt0837_5018.txt`.
#[expect(
    clippy::approx_constant,
    reason = "published data; J = 0.318 is an advance ratio, not 1/π"
)]
const RUN_5018: [TunnelPoint; 17] = [
    TunnelPoint {
        advance_ratio: 0.115,
        thrust_coefficient: 0.1077,
        power_coefficient: 0.0476,
    },
    TunnelPoint {
        advance_ratio: 0.143,
        thrust_coefficient: 0.1038,
        power_coefficient: 0.0472,
    },
    TunnelPoint {
        advance_ratio: 0.172,
        thrust_coefficient: 0.0993,
        power_coefficient: 0.0465,
    },
    TunnelPoint {
        advance_ratio: 0.199,
        thrust_coefficient: 0.0953,
        power_coefficient: 0.0459,
    },
    TunnelPoint {
        advance_ratio: 0.231,
        thrust_coefficient: 0.0908,
        power_coefficient: 0.0452,
    },
    TunnelPoint {
        advance_ratio: 0.262,
        thrust_coefficient: 0.0856,
        power_coefficient: 0.0442,
    },
    TunnelPoint {
        advance_ratio: 0.289,
        thrust_coefficient: 0.0811,
        power_coefficient: 0.0433,
    },
    TunnelPoint {
        advance_ratio: 0.318,
        thrust_coefficient: 0.0766,
        power_coefficient: 0.0426,
    },
    TunnelPoint {
        advance_ratio: 0.349,
        thrust_coefficient: 0.0709,
        power_coefficient: 0.0413,
    },
    TunnelPoint {
        advance_ratio: 0.376,
        thrust_coefficient: 0.0660,
        power_coefficient: 0.0401,
    },
    TunnelPoint {
        advance_ratio: 0.408,
        thrust_coefficient: 0.0597,
        power_coefficient: 0.0383,
    },
    TunnelPoint {
        advance_ratio: 0.432,
        thrust_coefficient: 0.0549,
        power_coefficient: 0.0370,
    },
    TunnelPoint {
        advance_ratio: 0.460,
        thrust_coefficient: 0.0486,
        power_coefficient: 0.0351,
    },
    TunnelPoint {
        advance_ratio: 0.487,
        thrust_coefficient: 0.0428,
        power_coefficient: 0.0334,
    },
    TunnelPoint {
        advance_ratio: 0.519,
        thrust_coefficient: 0.0352,
        power_coefficient: 0.0312,
    },
    TunnelPoint {
        advance_ratio: 0.547,
        thrust_coefficient: 0.0280,
        power_coefficient: 0.0291,
    },
    TunnelPoint {
        advance_ratio: 0.576,
        thrust_coefficient: 0.0206,
        power_coefficient: 0.0268,
    },
];

/// The run at 6020 rpm, `apcsf_10x4.7_rd0840_6020.txt`.
const RUN_6020: [TunnelPoint; 16] = [
    TunnelPoint {
        advance_ratio: 0.408,
        thrust_coefficient: 0.0624,
        power_coefficient: 0.0397,
    },
    TunnelPoint {
        advance_ratio: 0.432,
        thrust_coefficient: 0.0576,
        power_coefficient: 0.0383,
    },
    TunnelPoint {
        advance_ratio: 0.458,
        thrust_coefficient: 0.0519,
        power_coefficient: 0.0366,
    },
    TunnelPoint {
        advance_ratio: 0.480,
        thrust_coefficient: 0.0471,
        power_coefficient: 0.0351,
    },
    TunnelPoint {
        advance_ratio: 0.507,
        thrust_coefficient: 0.0405,
        power_coefficient: 0.0331,
    },
    TunnelPoint {
        advance_ratio: 0.528,
        thrust_coefficient: 0.0354,
        power_coefficient: 0.0315,
    },
    TunnelPoint {
        advance_ratio: 0.551,
        thrust_coefficient: 0.0296,
        power_coefficient: 0.0297,
    },
    TunnelPoint {
        advance_ratio: 0.574,
        thrust_coefficient: 0.0235,
        power_coefficient: 0.0279,
    },
    TunnelPoint {
        advance_ratio: 0.601,
        thrust_coefficient: 0.0160,
        power_coefficient: 0.0254,
    },
    TunnelPoint {
        advance_ratio: 0.623,
        thrust_coefficient: 0.0100,
        power_coefficient: 0.0234,
    },
    TunnelPoint {
        advance_ratio: 0.652,
        thrust_coefficient: 0.0017,
        power_coefficient: 0.0207,
    },
    TunnelPoint {
        advance_ratio: 0.671,
        thrust_coefficient: -0.0039,
        power_coefficient: 0.0189,
    },
    TunnelPoint {
        advance_ratio: 0.700,
        thrust_coefficient: -0.0123,
        power_coefficient: 0.0160,
    },
    TunnelPoint {
        advance_ratio: 0.719,
        thrust_coefficient: -0.0178,
        power_coefficient: 0.0141,
    },
    TunnelPoint {
        advance_ratio: 0.747,
        thrust_coefficient: -0.0265,
        power_coefficient: 0.0112,
    },
    TunnelPoint {
        advance_ratio: 0.774,
        thrust_coefficient: -0.0347,
        power_coefficient: 0.0085,
    },
];

/// The run at 6513 rpm, `apcsf_10x4.7_rd0842_6513.txt`.
const RUN_6513: [TunnelPoint; 18] = [
    TunnelPoint {
        advance_ratio: 0.378,
        thrust_coefficient: 0.0698,
        power_coefficient: 0.0422,
    },
    TunnelPoint {
        advance_ratio: 0.400,
        thrust_coefficient: 0.0654,
        power_coefficient: 0.0409,
    },
    TunnelPoint {
        advance_ratio: 0.420,
        thrust_coefficient: 0.0616,
        power_coefficient: 0.0398,
    },
    TunnelPoint {
        advance_ratio: 0.440,
        thrust_coefficient: 0.0570,
        power_coefficient: 0.0383,
    },
    TunnelPoint {
        advance_ratio: 0.465,
        thrust_coefficient: 0.0517,
        power_coefficient: 0.0367,
    },
    TunnelPoint {
        advance_ratio: 0.486,
        thrust_coefficient: 0.0469,
        power_coefficient: 0.0351,
    },
    TunnelPoint {
        advance_ratio: 0.507,
        thrust_coefficient: 0.0420,
        power_coefficient: 0.0336,
    },
    TunnelPoint {
        advance_ratio: 0.531,
        thrust_coefficient: 0.0359,
        power_coefficient: 0.0318,
    },
    TunnelPoint {
        advance_ratio: 0.551,
        thrust_coefficient: 0.0306,
        power_coefficient: 0.0302,
    },
    TunnelPoint {
        advance_ratio: 0.579,
        thrust_coefficient: 0.0229,
        power_coefficient: 0.0277,
    },
    TunnelPoint {
        advance_ratio: 0.599,
        thrust_coefficient: 0.0176,
        power_coefficient: 0.0260,
    },
    TunnelPoint {
        advance_ratio: 0.618,
        thrust_coefficient: 0.0120,
        power_coefficient: 0.0242,
    },
    TunnelPoint {
        advance_ratio: 0.646,
        thrust_coefficient: 0.0044,
        power_coefficient: 0.0217,
    },
    TunnelPoint {
        advance_ratio: 0.665,
        thrust_coefficient: -0.0012,
        power_coefficient: 0.0197,
    },
    TunnelPoint {
        advance_ratio: 0.691,
        thrust_coefficient: -0.0089,
        power_coefficient: 0.0172,
    },
    TunnelPoint {
        advance_ratio: 0.708,
        thrust_coefficient: -0.0139,
        power_coefficient: 0.0155,
    },
    TunnelPoint {
        advance_ratio: 0.735,
        thrust_coefficient: -0.0219,
        power_coefficient: 0.0128,
    },
    TunnelPoint {
        advance_ratio: 0.755,
        thrust_coefficient: -0.0281,
        power_coefficient: 0.0106,
    },
];

/// The four wind-tunnel runs, in rising speed.
pub const RUNS: [Run; 4] = [
    Run {
        rpm: 4014.0,
        file: "apcsf_10x4.7_kt0836_4014.txt",
        points: &RUN_4014,
    },
    Run {
        rpm: 5018.0,
        file: "apcsf_10x4.7_kt0837_5018.txt",
        points: &RUN_5018,
    },
    Run {
        rpm: 6020.0,
        file: "apcsf_10x4.7_rd0840_6020.txt",
        points: &RUN_6020,
    },
    Run {
        rpm: 6513.0,
        file: "apcsf_10x4.7_rd0842_6513.txt",
        points: &RUN_6513,
    },
];
