//! The autopilot: a route's guidance and the energy loops together, asking the inner loops for an
//! attitude and throttle.

use super::energy::{EnergyGains, EnergyLoops, EnergyState};
use super::guidance::{Follower, GuidanceGains, Motion, RouteErrors};
use super::loops::{AttitudeDemand, WingState};
use super::route::Route;

/// A route being flown at its heights and airspeeds.
#[derive(Clone, Debug, PartialEq)]
pub struct Autopilot {
    follower: Follower,
    guidance: GuidanceGains,
    energy: EnergyLoops,
}

impl Autopilot {
    /// The autopilot at the start of `route`.
    #[must_use]
    pub const fn new(route: Route, guidance: GuidanceGains, energy: EnergyGains) -> Self {
        Self {
            follower: Follower::new(route, guidance),
            guidance,
            energy: EnergyLoops::new(energy),
        }
    }

    /// Flies `route` from its start from now on; what the energy loops have learned is kept.
    pub fn fly(&mut self, route: Route) {
        self.follower = Follower::new(route, self.guidance);
    }

    /// The route and how far along it the aircraft is.
    #[must_use]
    pub const fn follower(&self) -> &Follower {
        &self.follower
    }

    /// The error of an aircraft in `motion` beside the leg being flown.
    #[must_use]
    pub fn errors(&self, motion: &Motion) -> RouteErrors {
        self.follower.errors(motion.position_m)
    }

    /// Keeps up with how far along the route an aircraft in `motion` is that something else flies.
    pub fn watch(&mut self, motion: &Motion) {
        let _roll_and_target = self.follower.update(motion);
    }

    /// The attitude and throttle that follow the route after `dt_s`.
    pub fn demand(&mut self, state: &WingState, motion: &Motion, dt_s: f64) -> AttitudeDemand {
        let (roll_rad, wanted) = self.follower.update(motion);
        let found = EnergyState {
            height_m: -motion.position_m.z,
            climb_m_s: -motion.velocity_m_s.z,
            airspeed_m_s: state.airspeed_m_s,
            roll_rad: state.roll_rad,
        };
        let (pitch_rad, throttle) = self.energy.update(&wanted, &found, dt_s);
        AttitudeDemand {
            roll_rad,
            pitch_rad,
            throttle,
            ..AttitudeDemand::default()
        }
    }
}
