//! The filters that shape white noise into turbulence, Eqs. (WIND-13) to (WIND-15).
//!
//! In the time θ = t/τ, with τ = L/V, a filter's coefficients are pure numbers, so its state
//! stays meaningful while the scale length and the airspeed change. The state is the filtered
//! noise ξ and its derivatives, and a lagged copy of the output, whose lead over the copy is
//! the output's own lagged derivative.
//!
//! The noise is constant over a step (a zero-order hold), so the step solves a linear equation
//! with constant input exactly. [`Shaper::step`] sums that solution's Taylor series, which at
//! the step sizes the model accepts converges to rounding within [`TERMS`] terms.

use mjk_math::{StateHash, StateHasher};

/// Terms of the Taylor series.
const TERMS: u32 = 20;

/// √3, from the zero of Dryden's filter across the flight.
const SQRT_3: f64 = 1.732_050_807_568_877_2;

/// A shaping filter `(n₀ + n₁p + …)/(d₀ + d₁p + … + pᴺ)` of order `N`, driven by white noise of
/// the given intensity in the time θ.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Shape<const N: usize> {
    numerator: [f64; N],
    denominator: [f64; N],
    intensity: f64,
}

/// Dryden's filter along the flight, `(1 + p)/(1 + p)²`: written with a common factor so that
/// both spectra's filters have the same number of states.
pub(super) const DRYDEN_ALONG: Shape<2> = Shape {
    numerator: [1.0, 1.0],
    denominator: [1.0, 2.0],
    intensity: 2.0,
};

/// Dryden's filter across the flight, `(1 + √3p)(1 + p)/(1 + p)³`.
pub(super) const DRYDEN_ACROSS: Shape<3> = Shape {
    numerator: [1.0, 1.0 + SQRT_3, SQRT_3],
    denominator: [1.0, 3.0, 3.0],
    intensity: 1.0,
};

/// The approximation of von Kármán's spectrum along the flight.
pub(super) const KARMAN_ALONG: Shape<2> = Shape {
    numerator: [1.0 / 0.1987, 0.25 / 0.1987],
    denominator: [1.0 / 0.1987, 1.357 / 0.1987],
    intensity: 2.0,
};

/// The approximation of von Kármán's spectrum across the flight.
pub(super) const KARMAN_ACROSS: Shape<3> = Shape {
    numerator: [1.0 / 0.1539, 2.7478 / 0.1539, 0.3398 / 0.1539],
    denominator: [1.0 / 0.1539, 2.9958 / 0.1539, 1.9754 / 0.1539],
    intensity: 1.0,
};

/// A filter's state: ξ and its derivatives in θ, and the lagged output.
#[derive(Clone, Copy, Debug, PartialEq)]
struct State<const N: usize> {
    xi: [f64; N],
    lagged: f64,
}

impl<const N: usize> State<N> {
    /// `self + other`.
    fn plus(mut self, other: &Self) -> Self {
        for (mine, theirs) in self.xi.iter_mut().zip(other.xi) {
            *mine += theirs;
        }
        self.lagged += other.lagged;
        self
    }

    /// `self · factor`.
    fn times(mut self, factor: f64) -> Self {
        for value in &mut self.xi {
            *value *= factor;
        }
        self.lagged *= factor;
        self
    }
}

impl<const N: usize> Shape<N> {
    /// The filter's output in the state `xi`.
    fn output(&self, xi: &[f64; N]) -> f64 {
        self.numerator.iter().zip(xi).map(|(n, x)| n * x).sum()
    }

    /// The rate of the state in θ under the noise `noise`, Eq. (WIND-14); `lead` is τ over the
    /// lag of the copy.
    fn rate(&self, state: &State<N>, noise: f64, lead: f64) -> State<N> {
        let held: f64 = self
            .denominator
            .iter()
            .zip(&state.xi)
            .map(|(d, x)| d * x)
            .sum();
        // Each derivative feeds the one below it, and the highest takes the noise.
        let mut xi = [noise - held; N];
        for (slot, above) in xi.iter_mut().zip(state.xi.iter().skip(1)) {
            *slot = *above;
        }
        State {
            xi,
            lagged: lead * (self.output(&state.xi) - state.lagged),
        }
    }
}

impl Shape<2> {
    /// A state drawn from the filter's stationary distribution, Eq. (WIND-15).
    fn stationary(&self, normal: [f64; 2]) -> [f64; 2] {
        let [d0, d1] = self.denominator;
        let [first, second] = normal;
        let slope = self.intensity / (2.0 * d1);
        [libm::sqrt(slope / d0) * first, libm::sqrt(slope) * second]
    }
}

impl Shape<3> {
    /// A state drawn from the filter's stationary distribution, Eq. (WIND-15).
    fn stationary(&self, normal: [f64; 3]) -> [f64; 3] {
        let [d0, d1, d2] = self.denominator;
        let [first, second, third] = normal;
        let slope = self.intensity / (2.0 * (d1 * d2 - d0));
        let (value, curve) = (d2 * slope / d0, d1 * slope);
        // ξ and ξ″ have the covariance −slope: ξ is its regression on ξ″, and the rest.
        let xi_curve = libm::sqrt(curve) * third;
        let rest = libm::sqrt(value - slope * slope / curve);
        [
            rest * first - slope / curve * xi_curve,
            libm::sqrt(slope) * second,
            xi_curve,
        ]
    }
}

/// A shaping filter with its state. Its output has unit intensity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Shaper<const N: usize> {
    shape: Shape<N>,
    state: State<N>,
}

/// A filter's output after a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Shaped {
    /// The gust, in units of the intensity.
    pub value: f64,
    /// Its derivative, averaged over the lag, 1/s.
    pub rate_1_s: f64,
}

impl Shaper<2> {
    /// The filter, started from its stationary distribution.
    pub(super) fn started(shape: Shape<2>, normal: [f64; 2]) -> Self {
        Self::from_xi(shape, shape.stationary(normal))
    }
}

impl Shaper<3> {
    /// The filter, started from its stationary distribution.
    pub(super) fn started(shape: Shape<3>, normal: [f64; 3]) -> Self {
        Self::from_xi(shape, shape.stationary(normal))
    }
}

impl<const N: usize> Shaper<N> {
    fn from_xi(shape: Shape<N>, xi: [f64; N]) -> Self {
        let lagged = shape.output(&xi);
        Self {
            shape,
            state: State { xi, lagged },
        }
    }

    /// Advances by `dt_s` with the standard normal draw `normal`, held for the step, Eqs.
    /// (WIND-13) and (WIND-14), for a time scale `tau_s` and a lag of `lag_s`.
    pub(super) fn step(&mut self, dt_s: f64, tau_s: f64, lag_s: f64, normal: f64) -> Shaped {
        let step = dt_s / tau_s;
        let lead = tau_s / lag_s;
        let noise = libm::sqrt(self.shape.intensity / step) * normal;
        let mut term = self.shape.rate(&self.state, noise, lead).times(step);
        let mut next = self.state.plus(&term);
        for order in 2..=TERMS {
            let scale = step / f64::from(order);
            term = self.shape.rate(&term, 0.0, lead).times(scale);
            next = next.plus(&term);
        }
        self.state = next;
        let value = self.shape.output(&next.xi);
        Shaped {
            value,
            rate_1_s: (value - next.lagged) / lag_s,
        }
    }
}

impl<const N: usize> StateHash for Shaper<N> {
    fn hash_state(&self, hasher: &mut StateHasher) {
        for value in self.state.xi {
            hasher.write_f64(value);
        }
        hasher.write_f64(self.state.lagged);
    }
}

/// A first-order lag driven by white noise, with unit variance: the shape of the rolling gusts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Lagged {
    value: f64,
}

impl Lagged {
    /// The lag, started from its stationary distribution.
    pub(super) const fn started(normal: f64) -> Self {
        Self { value: normal }
    }

    /// Advances by `dt_s` with the draw `normal`, held for the step, Eq. (WIND-16).
    pub(super) fn step(&mut self, dt_s: f64, lag_s: f64, normal: f64) -> f64 {
        let fade = libm::exp(-dt_s / lag_s);
        let gain = (1.0 - fade) * libm::sqrt(2.0 * lag_s / dt_s);
        self.value = fade * self.value + gain * normal;
        self.value
    }
}

impl StateHash for Lagged {
    fn hash_state(&self, hasher: &mut StateHasher) {
        hasher.write_f64(self.value);
    }
}

#[cfg(test)]
mod tests {
    use mjk_math::{StateHash, StateHasher};

    use super::{
        DRYDEN_ACROSS, DRYDEN_ALONG, KARMAN_ACROSS, KARMAN_ALONG, Lagged, Shape, Shaper, State,
    };

    /// The covariance of a state made by `from_normals`, which is linear in its normals.
    fn covariance<const N: usize>(from_normals: impl Fn([f64; N]) -> [f64; N]) -> [[f64; N]; N] {
        let columns: [[f64; N]; N] =
            core::array::from_fn(|k| from_normals(core::array::from_fn(|i| f64::from(i == k))));
        core::array::from_fn(|i| {
            core::array::from_fn(|j| columns.iter().map(|c| c[i] * c[j]).sum())
        })
    }

    /// The largest entry of A·P + P·Aᵀ + q·B·Bᵀ, which is zero for the covariance `p` that the
    /// filter keeps under white noise of intensity q.
    fn lyapunov_residual<const N: usize>(shape: &Shape<N>, p: &[[f64; N]; N]) -> f64 {
        // A·P, a column at a time, from the filter's own rate without noise.
        let ap: [[f64; N]; N] = core::array::from_fn(|j| {
            let xi = core::array::from_fn(|i| p[i][j]);
            shape.rate(&State { xi, lagged: 0.0 }, 0.0, 0.0).xi
        });
        let entry = |i: usize, j: usize| {
            let noise = f64::from(i == N - 1 && j == N - 1) * shape.intensity;
            (ap[j][i] + ap[i][j] + noise).abs()
        };
        (0..N * N).map(|k| entry(k / N, k % N)).fold(0.0, f64::max)
    }

    /// The variance of the output for the covariance `p`.
    fn variance<const N: usize>(shape: &Shape<N>, p: &[[f64; N]; N]) -> f64 {
        let along: [f64; N] = core::array::from_fn(|i| shape.output(&p[i]));
        shape.output(&along)
    }

    #[test]
    fn the_first_state_has_the_covariance_the_filter_keeps() {
        for (shape, expected) in [(DRYDEN_ALONG, 1.0), (KARMAN_ALONG, 0.968_714)] {
            let p = covariance(|normal| shape.stationary(normal));
            assert!(lyapunov_residual(&shape, &p) < 1e-12);
            assert!((variance(&shape, &p) - expected).abs() < 1e-6);
        }
        for (shape, expected) in [(DRYDEN_ACROSS, 1.0), (KARMAN_ACROSS, 0.962_336)] {
            let p = covariance(|normal| shape.stationary(normal));
            assert!(lyapunov_residual(&shape, &p) < 1e-12);
            assert!((variance(&shape, &p) - expected).abs() < 1e-6);
        }
    }

    fn hash(state: &impl StateHash) -> u64 {
        let mut hasher = StateHasher::new();
        state.hash_state(&mut hasher);
        hasher.finish()
    }

    #[test]
    fn different_states_have_different_hashes() {
        let started = |normal| Shaper::<2>::started(DRYDEN_ALONG, normal);
        let first = started([0.5, 1.0]);
        assert_eq!(hash(&first), hash(&started([0.5, 1.0])));
        for normal in [[0.6, 1.0], [0.5, 1.1]] {
            assert_ne!(hash(&first), hash(&started(normal)));
        }
        let mut lagged_alone = first;
        lagged_alone.state.lagged += 1.0;
        assert_ne!(hash(&first), hash(&lagged_alone));
        assert_ne!(hash(&Lagged::started(0.5)), hash(&Lagged::started(0.6)));
    }
}
