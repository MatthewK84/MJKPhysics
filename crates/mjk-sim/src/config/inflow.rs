//! How a rotor's induced flow follows its loads
//! ([#109](https://github.com/MatthewK84/MJKPhysics/issues/109)).
//!
//! A `[propellers.<key>]` entry may set `inflow`: `quasi-steady`, the default, or `dynamic`, which
//! makes the induced flow a state that lags. Only tier 3, `bemt-oblique`, takes `dynamic`: it
//! needs blades and the wind across the disk. A run may override both, [`RotorChoice`].

use mjk_aero::rotor::{BladeSpread, InflowProfile, RotorError, RotorTier, calibrate};

use super::airframe::Airframe;
use super::rotor_model::{RotorModelError, bladed_propeller, hover_thrust_n, sea_level};
use super::rotors::Rotor;

/// How a rotor's induced flow follows its loads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InflowKind {
    /// At once.
    QuasiSteady,
    /// With a lag, by Pitt and Peters' three states.
    Dynamic,
}

impl InflowKind {
    /// Every kind.
    pub const ALL: [Self; 2] = [Self::QuasiSteady, Self::Dynamic];

    /// As written in a file.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::QuasiSteady => "quasi-steady",
            Self::Dynamic => "dynamic",
        }
    }

    /// The kind called `name`, or why there is none.
    ///
    /// # Errors
    ///
    /// The reason, naming the kinds there are.
    pub fn named(name: &str) -> Result<Self, String> {
        Self::ALL
            .into_iter()
            .find(|kind| kind.name() == name)
            .ok_or_else(|| {
                let names = Self::ALL.map(Self::name).join(", ");
                format!("unknown inflow `{name}`; expected {names}")
            })
    }
}

/// What a run asks of every rotor, over what its propeller names.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RotorChoice {
    /// The fidelity tier.
    pub tier: Option<RotorTier>,
    /// How the induced flow follows.
    pub inflow: Option<InflowKind>,
}

impl From<Option<RotorTier>> for RotorChoice {
    /// The tier, with the inflow each propeller names.
    fn from(tier: Option<RotorTier>) -> Self {
        Self { tier, inflow: None }
    }
}

/// The spread of the rotor's induced flow at its hover calibration, if `choice` or else its
/// propeller asks for dynamic inflow.
///
/// # Errors
///
/// A [`RotorModelError`] if the rotor is not at tier 3, or its blades are missing or refused.
pub fn inflow_profile(
    airframe: &Airframe,
    rotor: &Rotor,
    choice: RotorChoice,
) -> Result<Option<InflowProfile>, RotorModelError> {
    let Some(propeller) = airframe.propellers.get(&rotor.propeller) else {
        return Ok(None);
    };
    let model = &propeller.model;
    if choice.inflow.or(model.inflow) != Some(InflowKind::Dynamic) {
        return Ok(None);
    }
    let tier = choice.tier.or(model.tier);
    if tier != Some(RotorTier::BemtOblique) {
        return Err(RotorModelError::Inflow {
            propeller: rotor.propeller.clone(),
            tier,
        });
    }
    let refused = |error| RotorModelError::Rotor {
        propeller: rotor.propeller.clone(),
        error,
    };
    let bladed = bladed_propeller(propeller)
        .map_err(refused)?
        .ok_or_else(|| RotorModelError::Missing {
            propeller: rotor.propeller.clone(),
            tier: RotorTier::BemtOblique,
            field: "blade",
        })?;
    let air = sea_level();
    calibrate(&bladed, hover_thrust_n(airframe), &air)
        .and_then(|hover| bladed.inflow_profile(hover.speed_rad_s, &air))
        .map(Some)
        .map_err(refused)
}

/// How the blades of `rotor` spread its thrust, whatever model it flies; none if its propeller's file
/// has no blades.
///
/// # Errors
///
/// A [`RotorError`] if the blades are refused or never carry the hover thrust.
pub fn blade_spread(airframe: &Airframe, rotor: &Rotor) -> Result<Option<BladeSpread>, RotorError> {
    let propeller = airframe.propellers.get(&rotor.propeller);
    let Some(bladed) = propeller.map(bladed_propeller).transpose()?.flatten() else {
        return Ok(None);
    };
    let air = sea_level();
    let hover = calibrate(&bladed, hover_thrust_n(airframe), &air)?;
    BladeSpread::new(bladed, hover.speed_rad_s, &air).map(Some)
}

#[cfg(test)]
mod tests {
    use mjk_aero::rotor::RotorTier;

    use super::RotorChoice;

    /// Flights in `tests/` rely on this. Checking it here means a change that drops the tier fails
    /// in the library's own tests, which run first, rather than leaving them to fly the airframe's
    /// slower blade-element model.
    #[test]
    fn a_tier_alone_is_a_choice() {
        let choice = RotorChoice::from(Some(RotorTier::Table));
        assert_eq!(choice.tier, Some(RotorTier::Table));
        assert_eq!(choice.inflow, None);
    }
}
