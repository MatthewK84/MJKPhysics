//! Where on their disks the rotors of a vehicle carry their thrust
//! ([#68](https://github.com/MatthewK84/MJKPhysics/issues/68)), Eq. (LOAD-4).

use mjk_aero::rotor::{
    BladeSpread, DiskLoading, InducedFlow, RelativeWind, RotorError, RotorModel,
};
use mjk_dynamics::RigidBodyState;
use mjk_env::Air;
use mjk_env::wind::WindSample;
use mjk_math::{Body, Vec3};

use super::{Hub, MAX_ROTORS, Multirotor, RotorShare, VehicleRotor, rotor_axes};
use super::{ShareError, still_axes};
use crate::rotor_inflow::{DiskAxes, RotorInflow, advancing_side};

/// One rotor's disk: its loading, and where in the body its sectors are.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorLoading {
    /// The thrust and the induced flow over the disk. All zero for a stopped rotor.
    pub disk: DiskLoading,
    /// From the hub to the first sector, against the hub's motion through the air, body axes,
    /// a unit vector.
    pub trailing_b: Vec3<Body>,
    /// From the hub to the sector a quarter turn on, where the blades advance, body axes, a unit
    /// vector.
    pub advancing_b: Vec3<Body>,
    /// The hub's velocity through the air, along the rotor's thrust and across it.
    pub wind: RelativeWind,
}

impl Multirotor {
    /// Each rotor's loading in `state`, for the arguments of [`Multirotor::loads_in`] and the `shares`
    /// that it found with them: the sum over a disk is that share's force along the rotor's axis,
    /// Eq. (LOAD-4). A rotor that flies a model without blades has its thrust spread as its `blades`,
    /// if it has any, would spread it. None for a rotor whose model refuses its inputs.
    #[must_use]
    pub fn rotor_loadings(
        &self,
        state: &RigidBodyState,
        (speeds_rad_s, inflow): (&[f64], &[RotorInflow]),
        (air, wind): (&Air, Option<&WindSample>),
        (shares, blades): (&[RotorShare; MAX_ROTORS], &[Option<BladeSpread>]),
    ) -> Vec<Option<RotorLoading>> {
        let at = Hub {
            state,
            velocity_b: state.q_wb.inverse().rotate(state.velocity_m_s),
            air,
            wind,
        };
        let rotors = self.rotors.iter().zip(speeds_rad_s).zip(self.left);
        rotors
            .zip(shares)
            .enumerate()
            .map(|(index, (((rotor, &speed), left), share))| {
                let own = at
                    .loading(rotor, speed, inflow.get(index), blades_of(blades, index))
                    .ok()?;
                Some(RotorLoading {
                    disk: own.disk.scaled(share.ground.ratio * left),
                    ..own
                })
            })
            .collect()
    }
}

impl Hub<'_> {
    /// The rotor's loading out of ground effect.
    fn loading(
        &self,
        rotor: &VehicleRotor,
        speed_rad_s: f64,
        inflow: Option<&RotorInflow>,
        blades: Option<&BladeSpread>,
    ) -> Result<RotorLoading, ShareError> {
        let ground_b = self.velocity_b + self.state.omega_rad_s.cross(rotor.hub_b);
        let hub_velocity_b = self.through_air_b(ground_b, rotor.hub_b);
        let ([x, y, z], wind) = rotor_axes(rotor.axis_b, hub_velocity_b);
        let axes = if wind.edgewise_m_s <= 0.0 {
            still_axes(z)
        } else {
            DiskAxes { x, y }
        };
        let harmonics = inflow.map(|now| now.harmonics(&axes, rotor.spin));
        let disk = if speed_rad_s > 0.0 {
            disk(
                rotor,
                speed_rad_s,
                (self.air, wind),
                (harmonics.as_ref(), blades),
            )
            .map_err(ShareError::Rotor)?
        } else {
            DiskLoading {
                tip_m: rotor.radius_m,
                ..DiskLoading::default()
            }
        };
        Ok(RotorLoading {
            disk,
            trailing_b: -axes.x,
            advancing_b: advancing_side(axes.y, rotor.spin),
            wind,
        })
    }
}

/// The blades of rotor `index`, if they are known.
fn blades_of(blades: &[Option<BladeSpread>], index: usize) -> Option<&BladeSpread> {
    blades.get(index).and_then(Option::as_ref)
}

/// The disk of a turning rotor in `wind`, by the same model as its loads. One without blades has its
/// thrust spread as by those of `shape`, or evenly.
fn disk(
    rotor: &VehicleRotor,
    speed_rad_s: f64,
    (air, wind): (&Air, RelativeWind),
    (harmonics, shape): (Option<&InducedFlow>, Option<&BladeSpread>),
) -> Result<DiskLoading, RotorError> {
    if let Some(((blades, profile), now)) = rotor.dynamic().zip(harmonics) {
        return blades.disk_loading(speed_rad_s, wind, air, Some((profile, now)));
    }
    let axial = RelativeWind {
        edgewise_m_s: 0.0,
        ..wind
    };
    match &rotor.model {
        RotorModel::BemtOblique(blades) => blades.disk_loading(speed_rad_s, wind, air, None),
        RotorModel::Bemt(blades) => blades.disk_loading(speed_rad_s, axial, air, None),
        RotorModel::Coefficients(_) | RotorModel::Table(_) => {
            let loads = rotor.model.loads(speed_rad_s, wind, rotor.spin, air)?;
            let density = air.density_kg_m3;
            let even = DiskLoading::even(loads.thrust_n, rotor.radius_m, density, wind);
            let spread = shape.and_then(|own| own.at(loads.thrust_n, speed_rad_s, wind, air));
            Ok(spread.unwrap_or(even))
        }
    }
}
