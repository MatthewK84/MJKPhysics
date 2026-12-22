//! A body-rate loop on paper, Eq. (MR-3): the published PID gains on the rate error and one motor
//! lag, integrated on its own. In yaw the rotors' reaction acts too: speeding one up turns the body
//! the other way at once, before its drag has grown. It shares no code with the flight controller, the allocator, the
//! motors or the simulation loop, so it says what overshoot the gains and the lag alone give.

use mjk_control::multirotor::PidGains;

/// The integration step, s: a three-hundredth of the shortest lag here, or less.
const STEP_S: f64 = 1e-4;

/// Integration steps in a millisecond.
const STEPS_PER_MS: u32 = 10;

/// A rate loop of one axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RateLoop {
    /// Angular acceleration, rad/s², per rad/s of rate error, 1/s.
    pub p: f64,
    /// Per radian of its integral, 1/s².
    pub i: f64,
    /// Per rad/s² of angular acceleration, dimensionless.
    pub d: f64,
    /// The motors' time constant, s.
    pub lag_s: f64,
    /// The reaction to the rotors' spin-up, s: the moment it gives per unit rate of change of the
    /// moment that lags. Zero but in yaw.
    pub lead_s: f64,
}

impl RateLoop {
    /// The loop of `gains` with motors that lag by `lag_s` and react by `lead_s`.
    #[must_use]
    pub const fn new(gains: &PidGains, lag_s: f64, lead_s: f64) -> Self {
        Self {
            p: gains.p,
            i: gains.i,
            d: gains.d,
            lag_s,
            lead_s,
        }
    }

    /// The rate after each of the first `duration_ms` milliseconds of a unit step, from rest.
    #[must_use]
    pub fn unit_step(&self, duration_ms: u32) -> Vec<f64> {
        let (mut rate, mut acceleration, mut integral, mut lagged) = (0.0, 0.0, 0.0, 0.0);
        (0..duration_ms)
            .map(|_| {
                for _ in 0..STEPS_PER_MS {
                    let error = 1.0 - rate;
                    let asked = self.p * error + self.i * integral - self.d * acceleration;
                    integral += error * STEP_S;
                    let growth = (asked - lagged) / self.lag_s;
                    lagged += growth * STEP_S;
                    acceleration = lagged + self.lead_s * growth;
                    rate += acceleration * STEP_S;
                }
                rate
            })
            .collect()
    }
}
