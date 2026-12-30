//! Launching a fixed-wing aircraft
//! ([#58](https://github.com/MatthewK84/MJKPhysics/issues/58)): a hand or a bungee cord pushes it
//! along a straight line, Eqs. (LCH-1) to (LCH-4), and lets it go.
//!
//! Until then the launcher guides it: it carries the aircraft's weight and holds its attitude, so
//! that only the speed along the line changes.

use mjk_dynamics::{RigidBodyCoordinates, RigidBodyState};
use mjk_math::{StateHash, StateHasher, Vec3, World};

use crate::config::{Launch, PushConfig};

/// The push held for a step: a force along a line that depends on the way gone.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaunchPush {
    /// Where the line starts, m.
    from_m: Vec3<World>,
    /// The unit vector along it.
    along: Vec3<World>,
    /// The force at its start, N.
    force_n: f64,
    /// How much of it is lost with each meter, N/m.
    loss_n_m: f64,
    /// How far it pushes, m.
    stroke_m: f64,
}

impl LaunchPush {
    /// The force on an aircraft at `position_m`, N, Eq. (LCH-3).
    #[must_use]
    pub fn force_w(&self, position_m: Vec3<World>) -> Vec3<World> {
        let gone_m = (position_m - self.from_m).dot(self.along);
        if gone_m.total_cmp(&self.stroke_m).is_gt() {
            return Vec3::zero();
        }
        self.along * (self.force_n - self.loss_n_m * gone_m)
    }
}

/// A launcher, from the moment the aircraft lies in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Launcher {
    push: PushConfig,
    /// The aircraft as it lies there.
    start: RigidBodyState,
    along: Vec3<World>,
    motor_delay_s: f64,
    /// When it starts to push, s.
    wait_s: f64,
    /// When it let go, s, once it has.
    released_s: Option<f64>,
}

/// The impulse of a half-sine push of 1 N·s that lasts `duration_s`, up to `time_s`, Eq. (LCH-2).
fn delivered(time_s: f64, duration_s: f64) -> f64 {
    let part = (time_s / duration_s).min(1.0);
    0.5 * (1.0 - libm::cos(core::f64::consts::PI * part))
}

impl Launcher {
    /// The launcher of `launch` with the aircraft at rest at `start`, which it pushes along the
    /// unit vector `along`.
    #[must_use]
    pub const fn new(launch: &Launch, start: RigidBodyState, along: Vec3<World>) -> Self {
        Self {
            push: launch.push,
            start,
            along,
            motor_delay_s: launch.motor_delay_s,
            wait_s: launch.wait_s,
            released_s: None,
        }
    }

    /// When it let go, s; none while it still pushes.
    #[must_use]
    pub const fn released_s(&self) -> Option<f64> {
        self.released_s
    }

    /// True once the motor may run at `time_s`.
    #[must_use]
    pub fn frees_motor(&self, time_s: f64) -> bool {
        self.released_s
            .is_some_and(|released_s| time_s >= released_s + self.motor_delay_s)
    }

    /// The push for the step of `dt_s` that starts at `time_s`; none before it starts and once it has let go.
    #[must_use]
    pub fn push(&self, time_s: f64, dt_s: f64) -> Option<LaunchPush> {
        if self.released_s.is_some() || time_s < self.wait_s {
            return None;
        }
        let since_s = time_s - self.wait_s;
        let (force_n, loss_n_m, stroke_m) = match self.push {
            // Its mean over the step, so that the steps add up to the impulse.
            PushConfig::Hand {
                impulse_n_s,
                duration_s,
            } => {
                let gained = delivered(since_s + dt_s, duration_s) - delivered(since_s, duration_s);
                (impulse_n_s * gained / dt_s, 0.0, f64::INFINITY)
            }
            PushConfig::Bungee {
                force_n,
                end_force_n,
                stroke_m,
            } => (force_n, (force_n - end_force_n) / stroke_m, stroke_m),
        };
        Some(LaunchPush {
            from_m: self.start.position_m,
            along: self.along,
            force_n,
            loss_n_m,
            stroke_m,
        })
    }

    /// Guides the aircraft at the end of a step, at `time_s`, Eq. (LCH-1), and lets it go when the
    /// push is over.
    pub fn guide(&mut self, time_s: f64, body: &mut RigidBodyCoordinates) {
        if self.released_s.is_some() {
            return;
        }
        if time_s <= self.wait_s {
            *body = self.start.into();
            return;
        }
        let gone_m = (body.position - self.start.position_m).dot(self.along);
        // It does not slide back out of the launcher.
        let gone_m = gone_m.max(0.0);
        let speed_m_s = body.velocity.dot(self.along).max(0.0);
        *body = RigidBodyCoordinates::from(RigidBodyState {
            position_m: self.start.position_m + self.along * gone_m,
            velocity_m_s: self.along * speed_m_s,
            ..self.start
        });
        let is_over = match self.push {
            PushConfig::Hand { duration_s, .. } => time_s >= self.wait_s + duration_s,
            PushConfig::Bungee { stroke_m, .. } => gone_m >= stroke_m,
        };
        if is_over {
            self.released_s = Some(time_s);
        }
    }
}

impl StateHash for Launcher {
    /// When it let go, or never so far.
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.released_s.unwrap_or(f64::INFINITY).hash_state(hasher);
    }
}
