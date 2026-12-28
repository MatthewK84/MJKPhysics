//! A propeller's loads with the induced flow as a state, Eqs. (ROTF-15) to (ROTF-17)
//! ([#109](https://github.com/MatthewK84/MJKPhysics/issues/109)).
//!
//! The quasi-steady solve finds each annulus's induced velocity from the thrust of the moment, as
//! if the air answered at once. Here the induced flow is given, by Pitt and Peters' three states,
//! and the blades' loads give its rate. The uniform state keeps the shape along the blade that
//! the quasi-steady solve has in hover, Eq. (ROTF-16), so that in hover the two models agree.
//! There is no root to search for, so one evaluation is one pass over the blade elements.

use core::f64::consts::PI;

use mjk_env::Air;

use super::RotorError;
use super::bemt::{Flow, Propeller};
use super::blade::MAX_ANNULI;
use super::dynamic_inflow::{Drive, InducedFlow, induced_rate};
use super::flapping::{FlapHinge, Flapping, newton};
use super::oblique::{
    Azimuths, Disk, Edge, FLAP_TOLERANCE_RAD, RelativeWind, RotorLoads, Spin, spun,
};

/// The least flow down through the disk that the dynamic inflow allows, as a fraction of the
/// induced velocity in hover, Eq. (ROTF-17).
pub const LEAST_FLOW: f64 = 0.1;

/// How the uniform induced flow is spread along a blade, Eq. (ROTF-16): as the quasi-steady solve
/// spreads it in hover, relative to momentum theory's `v_h = √(T/(2ρπR²))`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InflowProfile {
    shape: [f64; MAX_ANNULI],
    hover_m_s: f64,
    speed_rad_s: f64,
}

/// A rotor's loads in a given induced flow, and the rate they give it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InflowLoads {
    /// The loads.
    pub loads: RotorLoads,
    /// The induced flow's rate, m/s² in each field.
    pub rate: InducedFlow,
    /// The air did not pass down through the disk, or the induced flow was upward, so the wake's
    /// flow was held at its least, Eq. (ROTF-17).
    pub held: bool,
}

impl InflowProfile {
    /// The induced velocity `v_h` in the hover the profile was made at, m/s.
    #[must_use]
    pub const fn hover_m_s(&self) -> f64 {
        self.hover_m_s
    }

    /// Each annulus's induced velocity over the uniform state, root to tip; past the blade's
    /// last annulus the entries are 0.
    #[must_use]
    pub const fn ratios(&self) -> &[f64; MAX_ANNULI] {
        &self.shape
    }

    /// The induced flow of that hover.
    #[must_use]
    pub const fn hover(&self) -> InducedFlow {
        InducedFlow::even(self.hover_m_s)
    }

    /// The induced flow of a hover at `speed_rad_s`, by a thrust that rises with its square: a
    /// start close enough to settled that the rest decays in a few milliseconds.
    #[must_use]
    pub fn hover_at(&self, speed_rad_s: f64) -> InducedFlow {
        InducedFlow::even(self.hover_m_s * (speed_rad_s / self.speed_rad_s))
    }
}

/// One disk in a given induced flow: its totals, and its thrust's moments weighted by `sin ψ`
/// and `cos ψ`, N·m.
struct Pass {
    disk: Disk,
    sine_n_m: f64,
    cosine_n_m: f64,
}

impl Propeller {
    /// The spread of the induced flow in hover at `speed_rad_s` in `air`, Eq. (ROTF-16).
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the speed is not positive and finite, or the propeller has no thrust
    /// there.
    pub fn inflow_profile(&self, speed_rad_s: f64, air: &Air) -> Result<InflowProfile, RotorError> {
        let thrust_n = self.solve(speed_rad_s, 0.0, air)?.thrust_n;
        if !(thrust_n.is_finite() && thrust_n > 0.0) {
            return Err(RotorError::Parameter {
                name: "the hover thrust",
                value: thrust_n,
            });
        }
        let radius_m = self.blade().radius_m();
        let hover_m_s = (thrust_n / (2.0 * air.density_kg_m3 * PI * radius_m * radius_m)).sqrt();
        let flow = Flow {
            speed_rad_s,
            axial_m_s: 0.0,
            density_kg_m3: air.density_kg_m3,
            viscosity_pa_s: air.dynamic_viscosity_pa_s,
        };
        let mut shape = [0.0; MAX_ANNULI];
        for (slot, annulus) in shape.iter_mut().zip(self.blade().annuli()) {
            *slot = self.annulus_inflow(annulus, &flow).0 / hover_m_s;
        }
        Ok(InflowProfile {
            shape,
            hover_m_s,
            speed_rad_s,
        })
    }

    /// The loads turning at `speed_rad_s` in the relative wind `wind`, spinning `spin`, in `air`,
    /// with the disk's induced flow `induced` spread along the blades by `profile`; and the rate
    /// those loads give the induced flow, Eqs. (ROTF-15) to (ROTF-17).
    ///
    /// Where the air does not pass down through the disk, the wake's flow is held at
    /// [`LEAST_FLOW`] of the hover's induced velocity and the result is flagged `held`.
    /// The harmonics' azimuth starts at the trailing position of the wind's edgewise motion.
    ///
    /// # Errors
    ///
    /// As [`Propeller::solve_oblique`].
    pub fn solve_with_inflow(
        &self,
        speed_rad_s: f64,
        wind: RelativeWind,
        spin: Spin,
        air: &Air,
        profile: &InflowProfile,
        induced: &InducedFlow,
    ) -> Result<InflowLoads, RotorError> {
        let edge = self.edge(speed_rad_s, wind, air)?;
        let azimuths = Azimuths::new();
        let along = self.spread(profile, induced);
        let (flapping, converged) = self.flap_hinge().map_or_else(
            || (Flapping::default(), true),
            |hinge| self.flap_in(&hinge, &edge, &azimuths, &along),
        );
        let pass = self.pass(&edge, &azimuths, &along, &flapping);
        let radius_m = self.blade().radius_m();
        let mass_n = air.density_kg_m3 * PI * radius_m * radius_m;
        let drive = Drive {
            axial_m_s: wind.axial_m_s,
            edgewise_m_s: wind.edgewise_m_s,
            radius_m,
            forcing: [
                pass.disk.thrust_n / mass_n,
                pass.sine_n_m / (mass_n * radius_m),
                pass.cosine_n_m / (mass_n * radius_m),
            ],
            least_m_s: LEAST_FLOW * profile.hover_m_s,
        };
        let (rate, held) = induced_rate(induced, &drive);
        let loads = self.loads(&pass.disk, &edge, flapping, converged, air);
        Ok(InflowLoads {
            loads: spun(loads, spin),
            rate,
            held,
        })
    }

    /// The rate of the induced flow `induced` of a stopped rotor in the relative wind `wind`,
    /// m/s² in each field: Eq. (ROTF-15) with no thrust, so the flow dies away.
    #[must_use]
    pub fn stopped_inflow_rate(
        &self,
        wind: RelativeWind,
        profile: &InflowProfile,
        induced: &InducedFlow,
    ) -> InducedFlow {
        let drive = Drive {
            axial_m_s: wind.axial_m_s,
            edgewise_m_s: wind.edgewise_m_s,
            radius_m: self.blade().radius_m(),
            forcing: [0.0; 3],
            least_m_s: LEAST_FLOW * profile.hover_m_s,
        };
        induced_rate(induced, &drive).0
    }

    /// `induced` at every annulus, Eq. (ROTF-16).
    pub(super) fn spread(
        &self,
        profile: &InflowProfile,
        induced: &InducedFlow,
    ) -> [InducedFlow; MAX_ANNULI] {
        let mut along = [InducedFlow::default(); MAX_ANNULI];
        let annuli = self.blade().annuli().zip(profile.shape);
        for (slot, (annulus, shape)) in along.iter_mut().zip(annuli) {
            let ratio = annulus.radius_m / self.blade().radius_m();
            *slot = InducedFlow {
                uniform_m_s: shape * induced.uniform_m_s,
                sine_m_s: ratio * induced.sine_m_s,
                cosine_m_s: ratio * induced.cosine_m_s,
            };
        }
        along
    }

    /// The flap angles with the induced flow held, Eq. (ROTF-10), and whether they settled.
    pub(super) fn flap_in(
        &self,
        hinge: &FlapHinge,
        edge: &Edge,
        azimuths: &Azimuths,
        along: &[InducedFlow; MAX_ANNULI],
    ) -> (Flapping, bool) {
        let inertial_n_m =
            hinge.inertia_kg_m2(self.blade()) * edge.flow.speed_rad_s * edge.flow.speed_rad_s;
        let residual = |flap: &Flapping| {
            let moments = self.flap_moments(edge, azimuths, along, flap);
            hinge.residual(flap, moments, inertial_n_m)
        };
        let flapping = newton(Flapping::default(), &residual);
        let settled = residual(&flapping)
            .iter()
            .all(|left_rad| left_rad.abs() <= FLAP_TOLERANCE_RAD);
        (flapping, settled)
    }

    /// One pass over the blade elements in the induced flow `along` the blade, Eqs. (ROTF-1),
    /// (ROTF-2), (ROTF-5) and (ROTF-6).
    fn pass(
        &self,
        edge: &Edge,
        azimuths: &Azimuths,
        along: &[InducedFlow; MAX_ANNULI],
        flapping: &Flapping,
    ) -> Pass {
        let blades = f64::from(self.blade().blades());
        let mut pass = Pass {
            disk: Disk::empty(),
            sine_n_m: 0.0,
            cosine_n_m: 0.0,
        };
        for (annulus, induced) in self.blade().annuli().zip(along) {
            let ring = self.ring(annulus, edge, azimuths, induced, flapping);
            pass.disk.add(&ring, annulus.radius_m, blades);
            // The harmonics are twice the means weighted by the cosine and the sine.
            let [_, cosine_n, sine_n] = ring.harmonics;
            pass.sine_n_m += 0.5 * blades * sine_n * annulus.radius_m;
            pass.cosine_n_m += 0.5 * blades * cosine_n * annulus.radius_m;
        }
        pass
    }
}
