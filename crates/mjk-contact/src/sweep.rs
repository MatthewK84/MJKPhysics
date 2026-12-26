//! When two moving shapes meet ([#55](https://github.com/MatthewK84/MJKPhysics/issues/55)), so
//! that a small fast body does not pass through a thin one between two steps.
//!
//! By conservative advancement: the bodies are moved forward by the time they need at least to
//! close the distance between them, until they touch.

use mjk_dynamics::RigidBodyState;

use crate::distance::{Separation, distance};
use crate::fixture::Fixture;

/// Shapes this close have met, m.
pub const TOUCHING_M: f64 = 1e-5;

/// Advances before the search settles for a time that is surely early enough.
const MAX_ADVANCES: usize = 64;

/// Where two moving shapes meet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Impact {
    /// The time from now, s.
    pub time_s: f64,
    /// The shapes' separation then: less than [`TOUCHING_M`], unless the search gave up early.
    pub separation: Separation,
}

/// A body after moving for `time_s` with the velocity and body rates it has.
fn moved(state: &RigidBodyState, time_s: f64) -> RigidBodyState {
    RigidBodyState {
        position_m: state.position_m + state.velocity_m_s * time_s,
        q_wb: state.q_wb.plus(state.omega_rad_s * time_s),
        ..*state
    }
}

/// When the fixture `a` on its body first meets `b` within `dt_s`, both moving at the velocity and
/// body rates they have; none if they do not, Eq. (COL-12).
#[must_use]
pub fn impact(
    a: (&Fixture, &RigidBodyState),
    b: (&Fixture, &RigidBodyState),
    dt_s: f64,
) -> Option<Impact> {
    let ((shape_a, state_a), (shape_b, state_b)) = (a, b);
    let spin = |fixture: &Fixture, state: &RigidBodyState| {
        let rate = state.omega_rad_s.norm();
        // A shape without an end does not turn; zero times infinity is no speed.
        if rate > 0.0 {
            rate * fixture.reach_m()
        } else {
            0.0
        }
    };
    let turning_m_s = spin(shape_a, state_a) + spin(shape_b, state_b);
    let approach = state_a.velocity_m_s - state_b.velocity_m_s;
    let mut time_s = 0.0;
    let mut met = None;
    for _ in 0..MAX_ADVANCES {
        let (then_a, then_b) = (moved(state_a, time_s), moved(state_b, time_s));
        let separation = distance(&shape_a.placed(&then_a), &shape_b.placed(&then_b));
        met = Some(Impact { time_s, separation });
        if separation.distance_m <= TOUCHING_M {
            break;
        }
        let closing_m_s = approach.dot(separation.normal) + turning_m_s;
        if closing_m_s <= 0.0 {
            return None;
        }
        time_s += (separation.distance_m - 0.5 * TOUCHING_M) / closing_m_s;
        if time_s.total_cmp(&dt_s).is_gt() {
            return None;
        }
    }
    met
}
