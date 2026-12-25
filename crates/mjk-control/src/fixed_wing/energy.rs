//! Speed and height held together by their energy, Eqs. (FWC-12) to (FWC-16), after Lambregts:
//! the throttle answers for the sum of climb and acceleration, the pitch for how it is shared.

use super::loops::WingControls;

/// The lag of the acceleration's filter, s: long enough that a propeller which answers the throttle
/// at once does not feed its own thrust back within a tick.
const ACCELERATION_LAG_S: f64 = 0.5;

/// The speed and height to hold.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EnergyDemand {
    /// Height, m.
    pub height_m: f64,
    /// The climb rate at which the height asked for changes, m/s.
    pub climb_m_s: f64,
    /// Airspeed, m/s.
    pub airspeed_m_s: f64,
}

/// What the energy loops read.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EnergyState {
    /// Height, m.
    pub height_m: f64,
    /// Climb rate, m/s.
    pub climb_m_s: f64,
    /// Airspeed, m/s.
    pub airspeed_m_s: f64,
    /// Roll, rad.
    pub roll_rad: f64,
}

/// The gains of the energy loops.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnergyGains {
    /// The controls of level flight, of which the throttle is used.
    pub trim: WingControls,
    /// The pitch of level flight, rad.
    pub trim_pitch_rad: f64,
    /// The angle of attack of level flight above that of no lift, rad.
    pub lift_rad: f64,
    /// Throttle per unit of slope climbed at constant airspeed.
    pub throttle_per_slope: f64,
    /// Climb rate per meter of height error, 1/s.
    pub height_per_s: f64,
    /// Acceleration per m/s of airspeed error, 1/s.
    pub speed_per_s: f64,
    /// Proportional gain on both errors of energy rate.
    pub p: f64,
    /// Integral gain on both, 1/s.
    pub i: f64,
    /// The steepest slope and the largest acceleration, in units of gravity, asked for.
    pub max_slope: f64,
    /// The airspeed below which height is given up for it, m/s.
    pub min_airspeed_m_s: f64,
    /// The airspeed above which height is kept no longer, m/s.
    pub max_airspeed_m_s: f64,
    /// Gravity, m/s².
    pub gravity_m_s2: f64,
}

/// The energy loops with their memory.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EnergyLoops {
    gains: EnergyGains,
    total: f64,
    shared: f64,
    /// The airspeed as the filter of the acceleration has it, m/s.
    smooth_m_s: Option<f64>,
    cut: Cut,
}

/// Which end of its range the throttle is at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Cut {
    None,
    Full,
    Idle,
}

/// The slope and acceleration in units of gravity: asked for and found.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Rates {
    slope: f64,
    speeding: f64,
}

impl EnergyLoops {
    /// The loops at rest.
    #[must_use]
    pub const fn new(gains: EnergyGains) -> Self {
        Self {
            gains,
            total: 0.0,
            shared: 0.0,
            smooth_m_s: None,
            cut: Cut::None,
        }
    }

    /// The gains.
    #[must_use]
    pub const fn gains(&self) -> &EnergyGains {
        &self.gains
    }

    /// The slope and acceleration found, Eq. (FWC-12).
    fn found(&mut self, state: &EnergyState, dt_s: f64) -> Rates {
        let before = self.smooth_m_s.unwrap_or(state.airspeed_m_s);
        let acceleration = (state.airspeed_m_s - before) / (ACCELERATION_LAG_S + dt_s);
        self.smooth_m_s = Some(before + acceleration * dt_s);
        Rates {
            slope: state.climb_m_s / state.airspeed_m_s.max(1.0),
            speeding: acceleration / self.gains.gravity_m_s2,
        }
    }

    /// The slope and acceleration asked for, Eq. (FWC-13).
    fn wanted(&self, demand: &EnergyDemand, state: &EnergyState) -> Rates {
        let gains = &self.gains;
        let most = gains.max_slope;
        let climb = gains.height_per_s * (demand.height_m - state.height_m) + demand.climb_m_s;
        let speeding = self.speeding_to(demand.airspeed_m_s, state);
        Rates {
            slope: (climb / state.airspeed_m_s.max(1.0)).clamp(-most, most),
            speeding: speeding.clamp(-most, most),
        }
    }

    /// The acceleration, in units of gravity, that closes the gap to `airspeed_m_s`.
    fn speeding_to(&self, airspeed_m_s: f64, state: &EnergyState) -> f64 {
        self.gains.speed_per_s * (airspeed_m_s - state.airspeed_m_s) / self.gains.gravity_m_s2
    }

    /// `wanted` with no more than the energy rate there is, `left`, while the throttle is at an end
    /// of its range, Eq. (FWC-15): the height comes first, until the airspeed nears the end of its
    /// envelope.
    fn shared_out(&self, wanted: &Rates, state: &EnergyState, left: f64) -> Rates {
        let gains = &self.gains;
        match self.cut {
            Cut::None => *wanted,
            Cut::Full => {
                let least = self.speeding_to(gains.min_airspeed_m_s, state);
                let speeding = wanted.speeding.min((left - wanted.slope).max(least));
                Rates {
                    slope: wanted.slope.min(left - speeding),
                    speeding,
                }
            }
            Cut::Idle => {
                let most = self.speeding_to(gains.max_airspeed_m_s, state);
                let speeding = wanted.speeding.max((left - wanted.slope).min(most));
                Rates {
                    slope: wanted.slope.max(left - speeding),
                    speeding,
                }
            }
        }
    }

    /// The throttle, from 0 to 1, for the sum of both rates, Eq. (FWC-14).
    fn throttle(&mut self, wanted: &Rates, found: &Rates, dt_s: f64) -> f64 {
        let gains = &self.gains;
        let sum = wanted.slope + wanted.speeding;
        let error = sum - found.slope - found.speeding;
        let asked =
            gains.trim.throttle + gains.throttle_per_slope * (sum + gains.p * error + self.total);
        let throttle = asked.clamp(0.0, 1.0);
        self.cut = if asked > throttle {
            Cut::Full
        } else if asked < throttle {
            Cut::Idle
        } else {
            self.total += gains.i * error * dt_s;
            Cut::None
        };
        throttle
    }

    /// The pitch, rad, for the share of each rate, Eq. (FWC-16).
    fn pitch(&mut self, shares: &Rates, found: &Rates, roll_rad: f64, dt_s: f64) -> f64 {
        let gains = &self.gains;
        let error = 0.5 * (shares.slope - found.slope - shares.speeding + found.speeding);
        let load = 1.0 / libm::cos(roll_rad).max(0.5);
        let turning = gains.lift_rad * (load - 1.0);
        let pitch = gains.trim_pitch_rad + turning + shares.slope + gains.p * error + self.shared;
        self.shared += gains.i * error * dt_s;
        pitch
    }

    /// The pitch, rad, and throttle, from 0 to 1, that bring the aircraft to `demand` after
    /// `dt_s`. The throttle is given the whole demand, and the pitch what the throttle can serve.
    pub fn update(&mut self, demand: &EnergyDemand, state: &EnergyState, dt_s: f64) -> (f64, f64) {
        let found = self.found(state, dt_s);
        let wanted = self.wanted(demand, state);
        let throttle = self.throttle(&wanted, &found, dt_s);
        let shares = self.shared_out(&wanted, state, found.slope + found.speeding);
        let pitch = self.pitch(&shares, &found, state.roll_rad, dt_s);
        (pitch, throttle)
    }
}
