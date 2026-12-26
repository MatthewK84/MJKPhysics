//! What is drawn besides the aircraft itself: the load on its rope, and the parts that came off.

use mjk_dynamics::RigidBodyState;
use mjk_math::Vec3;

use super::coordinates;
use crate::flight::breakage::Breakage;
use crate::flight::contacts::Contacts;
use crate::flight::slung::Slung;
use crate::scenario::ROTORS;

/// The numbers of a place and an attitude.
const POSE_LEN: usize = 7;

/// The parts that can come off: each rotor's propeller, and the battery after them.
const PARTS: usize = ROTORS + 1;

/// The center of mass's shift, the rope's two ends, the load, and the parts.
pub const AROUND_LEN: usize = 9 + POSE_LEN * (1 + PARTS);

/// The numbers of what is around an aircraft, in the order of
/// [`TELEMETRY_FIELDS`](super::TELEMETRY_FIELDS).
pub type Around = [f64; AROUND_LEN];

/// Where `state` is, and its attitude, scalar first; NaN without one.
fn pose(state: Option<&RigidBodyState>) -> [f64; POSE_LEN] {
    state.map_or([f64::NAN; POSE_LEN], |state| {
        let at = state.position_m;
        let q = state.q_wb.unit_quat().quat();
        [at.x, at.y, at.z, q.w, q.x, q.y, q.z]
    })
}

/// What `contacts` know of the things around an aircraft in state `aircraft`. NaN stands for what is
/// not there, but a center of mass that nothing has moved is where it was.
pub fn around(contacts: Option<&Contacts>, aircraft: Option<&RigidBodyState>) -> Around {
    let breakage = contacts.and_then(Contacts::breakage);
    let shift_m = breakage.map_or_else(Vec3::zero, Breakage::shift_m);
    let load = contacts.and_then(Contacts::load);
    let ends = load.zip(aircraft).map(|(load, own)| load.ends_w(own));
    let mut parts = [[f64::NAN; POSE_LEN]; PARTS];
    for part in breakage.into_iter().flat_map(Breakage::loose) {
        if let Some(slot) = parts.get_mut(part.rotor.unwrap_or(ROTORS)) {
            *slot = pose(Some(&part.state));
        }
    }
    let values = shift_m
        .to_array()
        .into_iter()
        .chain(coordinates(ends.map(|[top, _]| top)))
        .chain(coordinates(ends.map(|[_, end]| end)))
        .chain(pose(load.map(Slung::state)))
        .chain(parts.into_iter().flatten());
    let mut row = [f64::NAN; AROUND_LEN];
    for (slot, value) in row.iter_mut().zip(values) {
        *slot = value;
    }
    row
}
