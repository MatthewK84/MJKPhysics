//! Seventh-degree polynomial segments, Eqs. (TRAJ-1) to (TRAJ-4).
//!
//! A segment of duration `T` is stored in normalized time `τ = t/T ∈ [0, 1]`, where its
//! coefficients stay of the order of the distances flown whatever `T` is. Its endpoint
//! derivatives fix it: position, velocity, acceleration and jerk at each end.

/// The coefficients of `τ⁰` to `τ⁷` from the endpoint derivatives `e`: position, velocity,
/// acceleration and jerk at `τ = 0`, then at `τ = 1`, each `k`-th derivative taken in `τ`, that
/// is multiplied by `Tᵏ`. The inverse of the endpoint map, Eq. (TRAJ-2); its entries are exact.
pub const HERMITE: [[f64; 8]; 8] = [
    [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0],
    [0.0, 0.0, 0.0, 1.0 / 6.0, 0.0, 0.0, 0.0, 0.0],
    [-35.0, -20.0, -5.0, -2.0 / 3.0, 35.0, -15.0, 2.5, -1.0 / 6.0],
    [84.0, 45.0, 10.0, 1.0, -84.0, 39.0, -7.0, 0.5],
    [-70.0, -36.0, -7.5, -2.0 / 3.0, 70.0, -34.0, 6.5, -0.5],
    [20.0, 10.0, 2.0, 1.0 / 6.0, -20.0, 10.0, -2.0, 1.0 / 6.0],
];

/// The snap cost `∫₀¹ (d⁴p/dτ⁴)² dτ` of the segment with endpoint derivatives `e`, as the
/// quadratic form `eᵀ R e`, Eq. (TRAJ-4). `R = Hᵀ Q H` with `H` [`HERMITE`]; its entries are
/// integers.
pub const SNAP_COST: [[f64; 8]; 8] = [
    [
        100_800.0, 50_400.0, 10_080.0, 840.0, -100_800.0, 50_400.0, -10_080.0, 840.0,
    ],
    [
        50_400.0, 25_920.0, 5_400.0, 480.0, -50_400.0, 24_480.0, -4_680.0, 360.0,
    ],
    [
        10_080.0, 5_400.0, 1_200.0, 120.0, -10_080.0, 4_680.0, -840.0, 60.0,
    ],
    [840.0, 480.0, 120.0, 16.0, -840.0, 360.0, -60.0, 4.0],
    [
        -100_800.0, -50_400.0, -10_080.0, -840.0, 100_800.0, -50_400.0, 10_080.0, -840.0,
    ],
    [
        50_400.0, 24_480.0, 4_680.0, 360.0, -50_400.0, 25_920.0, -5_400.0, 480.0,
    ],
    [
        -10_080.0, -4_680.0, -840.0, -60.0, 10_080.0, -5_400.0, 1_200.0, -120.0,
    ],
    [840.0, 360.0, 60.0, 4.0, -840.0, 480.0, -120.0, 16.0],
];

/// `j!/(j − k)!`, the factor the `k`-th derivative of `τʲ` brings, for `k` from 0 to 4.
pub const FALLING: [[f64; 8]; 5] = [
    [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
    [0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0],
    [0.0, 0.0, 2.0, 6.0, 12.0, 20.0, 30.0, 42.0],
    [0.0, 0.0, 0.0, 6.0, 24.0, 60.0, 120.0, 210.0],
    [0.0, 0.0, 0.0, 0.0, 24.0, 120.0, 360.0, 840.0],
];

/// A seventh-degree polynomial in normalized time over a segment, Eq. (TRAJ-1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Polynomial7 {
    /// Coefficients of `τ⁰` to `τ⁷`.
    coefficients: [f64; 8],
    /// The segment's duration `T`, s.
    duration_s: f64,
}

impl Polynomial7 {
    /// The segment of `duration_s` with derivatives `start` at its start and `end` at its end:
    /// position, velocity, acceleration and jerk, in seconds.
    #[must_use]
    pub fn from_endpoints(start: [f64; 4], end: [f64; 4], duration_s: f64) -> Self {
        debug_assert!(duration_s > 0.0, "a segment lasts a positive time");
        let mut scale = 1.0;
        let mut e = [0.0; 8];
        let (head, tail) = e.split_at_mut(4);
        for ((left, right), (from, to)) in head.iter_mut().zip(tail).zip(start.iter().zip(end)) {
            *left = from * scale;
            *right = to * scale;
            scale *= duration_s;
        }
        let coefficients = HERMITE.map(|row| row.iter().zip(&e).map(|(h, value)| h * value).sum());
        Self {
            coefficients,
            duration_s,
        }
    }

    /// Position, velocity, acceleration, jerk and snap `time_s` into the segment, Eq. (TRAJ-3).
    #[must_use]
    pub fn derivatives(&self, time_s: f64) -> [f64; 5] {
        let tau = time_s / self.duration_s;
        let per_second = 1.0 / self.duration_s;
        let mut scale = 1.0;
        let mut out = [0.0; 5];
        for (order, (slot, falling)) in out.iter_mut().zip(&FALLING).enumerate() {
            let in_tau = self
                .coefficients
                .iter()
                .zip(falling)
                .skip(order)
                .rev()
                .fold(0.0, |sum, (coefficient, factor)| {
                    sum * tau + coefficient * factor
                });
            *slot = in_tau * scale;
            scale *= per_second;
        }
        out
    }

    /// The segment's duration, s.
    #[must_use]
    pub const fn duration_s(&self) -> f64 {
        self.duration_s
    }

    /// The coefficients of `τ⁰` to `τ⁷`.
    #[must_use]
    pub const fn coefficients(&self) -> [f64; 8] {
        self.coefficients
    }
}
