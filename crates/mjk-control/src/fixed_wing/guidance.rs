//! Following a route, Eqs. (FWC-19) and (FWC-20), after Park, Deyst and How: the aircraft always
//! turns onto the arc that meets the path a fixed time ahead of it.

use libm::atan;
use mjk_math::{Vec3, World};

use super::energy::EnergyDemand;
use super::route::{Leg, Route};

/// The outer loops' reading of the aircraft over the ground.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Motion {
    /// Position, world axes, m.
    pub position_m: Vec3<World>,
    /// Velocity over the ground, world axes, m/s.
    pub velocity_m_s: Vec3<World>,
}

/// How a route is followed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuidanceGains {
    /// The time to the point aimed at, s.
    pub lead_s: f64,
    /// How long before a leg's end the next begins, s: about what a bank takes.
    pub switch_s: f64,
    /// Gravity, m/s².
    pub gravity_m_s2: f64,
}

/// An aircraft's error beside the leg it flies.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RouteErrors {
    /// How far to the right of it, m.
    pub right_m: f64,
    /// How far above it, m.
    pub above_m: f64,
}

/// A route being flown.
#[derive(Clone, Debug, PartialEq)]
pub struct Follower {
    route: Route,
    gains: GuidanceGains,
    index: usize,
    /// How far along the leg, counted over whole turns, m.
    along_m: f64,
}

/// The bank, rad, that turns the aircraft of `motion` onto the arc through `aim`, Eq. (FWC-20).
#[must_use]
pub fn bank_toward(aim: [f64; 2], motion: &Motion, gains: &GuidanceGains) -> f64 {
    let (north, east) = (motion.velocity_m_s.x, motion.velocity_m_s.y);
    let speed = libm::hypot(north, east).max(1.0);
    let ahead = aim[0] - motion.position_m.x;
    let right = aim[1] - motion.position_m.y;
    let distance = libm::hypot(ahead, right).max(1.0);
    let sine = (north * right - east * ahead) / (speed * distance);
    let facing = (north * ahead + east * right).is_sign_positive();
    // Facing away from the point, the sharpest turn toward it.
    let turning = if facing { sine } else { 1.0_f64.copysign(sine) };
    atan(2.0 * speed * turning / (gains.lead_s * gains.gravity_m_s2))
}

impl Follower {
    /// `route` from its start.
    #[must_use]
    pub const fn new(route: Route, gains: GuidanceGains) -> Self {
        Self {
            route,
            gains,
            index: 0,
            along_m: 0.0,
        }
    }

    /// The route.
    #[must_use]
    pub const fn route(&self) -> &Route {
        &self.route
    }

    /// The leg being flown, counted from 0.
    #[must_use]
    pub const fn index(&self) -> usize {
        self.index
    }

    /// The leg being flown.
    #[must_use]
    pub fn leg(&self) -> Option<&Leg> {
        self.route.legs().get(self.index)
    }

    /// The error of an aircraft at `position_m` beside the leg being flown.
    #[must_use]
    pub fn errors(&self, position_m: Vec3<World>) -> RouteErrors {
        self.leg().map_or_else(RouteErrors::default, |leg| {
            let beside = leg.beside(position_m);
            RouteErrors {
                right_m: beside.right_m,
                above_m: -position_m.z - leg.height_m(self.unwound(leg, beside.along_m)),
            }
        })
    }

    /// `along_m` on `leg` with the whole turns flown so far.
    fn unwound(&self, leg: &Leg, along_m: f64) -> f64 {
        leg.lap_m().map_or(along_m, |lap| {
            along_m + lap * libm::round((self.along_m - along_m) / lap)
        })
    }

    /// Moves on along the route for an aircraft in `motion`.
    fn advance(&mut self, motion: &Motion) {
        let speed = libm::hypot(motion.velocity_m_s.x, motion.velocity_m_s.y);
        for _ in 0..self.route.legs().len() {
            let Some(leg) = self.leg() else { return };
            let along = self.unwound(leg, leg.beside(motion.position_m).along_m);
            if along + self.gains.switch_s * speed < leg.length_m() {
                self.along_m = along;
                return;
            }
            self.index += 1;
            self.along_m = 0.0;
        }
    }

    /// The bank, rad, and the height and airspeed that follow the route.
    pub fn update(&mut self, motion: &Motion) -> (f64, EnergyDemand) {
        self.advance(motion);
        let speed = libm::hypot(motion.velocity_m_s.x, motion.velocity_m_s.y);
        let Some(leg) = self.leg() else {
            return (0.0, EnergyDemand::default());
        };
        let aim = leg.aim(motion.position_m, self.gains.lead_s * speed.max(1.0));
        let demand = EnergyDemand {
            height_m: leg.height_m(self.along_m),
            climb_m_s: leg.slope() * speed,
            airspeed_m_s: leg.airspeed_m_s(),
        };
        (bank_toward(aim, motion, &self.gains), demand)
    }
}
