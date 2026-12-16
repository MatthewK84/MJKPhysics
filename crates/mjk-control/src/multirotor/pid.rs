//! A PID loop on one axis with a filtered derivative, a clamped integral and feedforward,
//! Eq. (MRC-1).

use core::f64::consts::TAU;

/// One axis's gains, in the units of its loop's output per unit of its error.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PidGains {
    /// Proportional gain.
    pub p: f64,
    /// Integral gain, per second.
    pub i: f64,
    /// Derivative gain, seconds; it acts on the measurement, not the error, so a step in the
    /// setpoint gives no kick.
    pub d: f64,
    /// Feedforward gain on the setpoint.
    pub ff: f64,
    /// The largest magnitude of the integral term, in the units of the output.
    pub integral_limit: f64,
    /// The derivative filter's cutoff, Hz; zero or less leaves it unfiltered.
    pub d_cutoff_hz: f64,
}

impl PidGains {
    /// A proportional loop: no integral, derivative or feedforward.
    #[must_use]
    pub const fn proportional(p: f64) -> Self {
        Self {
            p,
            i: 0.0,
            d: 0.0,
            ff: 0.0,
            integral_limit: 0.0,
            d_cutoff_hz: 0.0,
        }
    }
}

/// One axis's memory: the integral, the filtered derivative and the last measurement.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pid {
    integral: f64,
    derivative: f64,
    last: Option<f64>,
}

impl Pid {
    /// At rest: no integral and no history.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            integral: 0.0,
            derivative: 0.0,
            last: None,
        }
    }

    /// The integral term, in the units of the output.
    #[must_use]
    pub const fn integral(&self) -> f64 {
        self.integral
    }

    /// The output for `setpoint` and `measurement` after `dt_s`, Eq. (MRC-1). With `hold`, the
    /// integral keeps its value: its loop's output was cut on the last step and more of it
    /// would only wind up.
    pub fn update(
        &mut self,
        gains: &PidGains,
        setpoint: f64,
        measurement: f64,
        dt_s: f64,
        hold: bool,
    ) -> f64 {
        let error = setpoint - measurement;
        let raw = self.last.map_or(0.0, |last| (measurement - last) / dt_s);
        self.last = Some(measurement);
        self.derivative += smoothing(gains.d_cutoff_hz, dt_s) * (raw - self.derivative);
        let output =
            gains.p * error + self.integral - gains.d * self.derivative + gains.ff * setpoint;
        if !hold {
            let limit = gains.integral_limit.abs();
            self.integral = (self.integral + gains.i * error * dt_s)
                .min(limit)
                .max(-limit);
        }
        output
    }
}

/// The weight of a new sample in a first-order low-pass filter at `cutoff_hz` sampled every
/// `dt_s`, Eq. (MRC-1); 1, no filtering, for a cutoff of zero or less.
fn smoothing(cutoff_hz: f64, dt_s: f64) -> f64 {
    if cutoff_hz.is_nan() || cutoff_hz <= 0.0 {
        return 1.0;
    }
    let time_constant_s = 1.0 / (TAU * cutoff_hz);
    dt_s / (dt_s + time_constant_s)
}
