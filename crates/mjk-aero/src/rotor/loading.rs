//! Where on its disk a rotor carries its thrust
//! ([#68](https://github.com/MatthewK84/MJKPhysics/issues/68)), Eqs. (LOAD-1) to (LOAD-3), (LOAD-9) and (LOAD-10).
//!
//! The blade elements' loads and the induced flow of the solves behind [`RotorModel`], read out ring
//! by ring and sector by sector instead of summed. A rotor without blades presses evenly on the air.
//!
//! [`RotorModel`]: super::RotorModel

use core::f64::consts::PI;

use mjk_env::Air;

use super::RotorError;
use super::airfoil::count;
use super::bemt::{BISECTION_STEPS, Propeller};
use super::blade::{Annulus, MAX_ANNULI};
use super::dynamic_inflow::InducedFlow;
use super::flapping::Flapping;
use super::inflow_loads::InflowProfile;
use super::oblique::{AZIMUTHS, Azimuths, Edge, RelativeWind};

/// The fore-and-aft slope of a skewed wake's induced flow, `15π/32`, Eq. (LOAD-9).
const WAKE_SLOPE: f64 = 15.0 * PI / 32.0;

/// The rings of a disk's loading, equally wide from the blades' root to their tip.
pub const LOADING_RINGS: usize = 8;

/// The sectors of each ring: the azimuths at which the blade elements are solved.
pub const LOADING_SECTORS: usize = AZIMUTHS;

/// One number for each sector of each ring, from the root outward.
type Rings = [[f64; LOADING_SECTORS]; LOADING_RINGS];

/// The thrust and the induced flow over a rotor's disk. Sector `k` is centered `k` sectors from the
/// trailing position, in the direction in which the rotor turns.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DiskLoading {
    /// Where the rings begin, m.
    pub root_m: f64,
    /// Where they end, m.
    pub tip_m: f64,
    /// Thrust over area, averaged over a turn of the blades, Pa.
    pub pressure_pa: Rings,
    /// The induced velocity, positive down through the disk, m/s.
    pub induced_m_s: Rings,
}

/// `speed_m_s` along a push of `push_n`, instead of along the rotor's own axis, or back.
fn along(push_n: f64, speed_m_s: f64) -> f64 {
    speed_m_s * push_n.signum()
}

/// The induced velocity of an evenly loaded rotor of radius `radius_m` that carries `thrust_n` in
/// air of `density_kg_m3` and in the relative wind `wind`: Glauert's
/// `v = T/(2ρπR²√(V_x² + (V_z + v)²))`, Eq. (LOAD-3).
#[must_use]
pub fn momentum_induced_m_s(
    thrust_n: f64,
    radius_m: f64,
    density_kg_m3: f64,
    wind: RelativeWind,
) -> f64 {
    let hover_sq = thrust_n.abs() / (2.0 * density_kg_m3 * PI * radius_m * radius_m);
    // A rotor that pulls the other way sees the wind from its other side.
    let axial_m_s = along(thrust_n, wind.axial_m_s);
    let (mut low, mut high) = (0.0, axial_m_s.abs() + hover_sq.sqrt());
    for _ in 0..BISECTION_STEPS {
        let mid = f64::midpoint(low, high);
        if mid * libm::hypot(wind.edgewise_m_s, axial_m_s + mid) < hover_sq {
            low = mid;
        } else {
            high = mid;
        }
    }
    along(thrust_n, f64::midpoint(low, high))
}

impl DiskLoading {
    /// An evenly loaded rotor of radius `radius_m` that carries `thrust_n`, as
    /// [`momentum_induced_m_s`].
    #[must_use]
    pub fn even(thrust_n: f64, radius_m: f64, density_kg_m3: f64, wind: RelativeWind) -> Self {
        let pressure_pa = thrust_n / (PI * radius_m * radius_m);
        let induced_m_s = momentum_induced_m_s(thrust_n, radius_m, density_kg_m3, wind);
        Self {
            root_m: 0.0,
            tip_m: radius_m,
            pressure_pa: [[pressure_pa; LOADING_SECTORS]; LOADING_RINGS],
            induced_m_s: [[induced_m_s; LOADING_SECTORS]; LOADING_RINGS],
        }
    }

    /// The same with `share` of the pressure, as near the ground or with a broken blade.
    #[must_use]
    pub fn scaled(self, share: f64) -> Self {
        Self {
            pressure_pa: self.pressure_pa.map(|ring| ring.map(|own| own * share)),
            ..self
        }
    }

    /// The same spread for a disk that carries `thrust_n`, Eq. (LOAD-10); none if this one does not push
    /// the same way.
    #[must_use]
    pub fn carrying(self, thrust_n: f64) -> Option<Self> {
        let share = thrust_n / self.thrust_n();
        (share.is_finite() && share > 0.0).then(|| self.scaled(share))
    }

    /// Where ring `index` begins and ends, m.
    fn edges_m(&self, index: usize) -> [f64; 2] {
        let width_m = (self.tip_m - self.root_m) / count(LOADING_RINGS);
        [index, index + 1].map(|edge| self.root_m + count(edge) * width_m)
    }

    /// The area of one sector of each ring, m², Eq. (LOAD-1).
    #[must_use]
    pub fn areas_m2(&self) -> [f64; LOADING_RINGS] {
        let mut areas = [0.0; LOADING_RINGS];
        for (index, area) in areas.iter_mut().enumerate() {
            let [inner_m, outer_m] = self.edges_m(index);
            *area = PI * (outer_m * outer_m - inner_m * inner_m) / count(LOADING_SECTORS);
        }
        areas
    }

    /// The thrust of the whole disk, N: every sector's pressure over its area.
    #[must_use]
    pub fn thrust_n(&self) -> f64 {
        let rings = self.pressure_pa.iter().zip(self.areas_m2());
        rings
            .map(|(ring, area_m2)| ring.iter().sum::<f64>() * area_m2)
            .sum()
    }

    /// Adds what the blades carry on `annulus`, N in each sector, and the induced flow there: each
    /// ring gets the share of the annulus that lies in it, Eq. (LOAD-2). Until all are in, the
    /// sums are of thrust and of flow times width.
    fn add(&mut self, annulus: &Annulus, thrust_n: &[f64; AZIMUTHS], induced: &[f64; AZIMUTHS]) {
        let inner_m = annulus.radius_m - 0.5 * annulus.width_m;
        let outer_m = annulus.radius_m + 0.5 * annulus.width_m;
        for index in 0..LOADING_RINGS {
            let [from_m, to_m] = self.edges_m(index);
            let within_m = (outer_m.min(to_m) - inner_m.max(from_m)).max(0.0);
            add_scaled(
                &mut self.pressure_pa,
                index,
                thrust_n,
                within_m / annulus.width_m,
            );
            add_scaled(
                &mut self.induced_m_s,
                index,
                induced,
                within_m / (to_m - from_m),
            );
        }
    }

    /// Thrust into pressure, once every annulus is in.
    fn over_areas(mut self) -> Self {
        let areas = self.areas_m2();
        for (ring, area_m2) in self.pressure_pa.iter_mut().zip(areas) {
            *ring = ring.map(|own| own / area_m2);
        }
        self
    }
}

/// How a propeller's blades spread a thrust that another model has found, Eqs. (LOAD-9) and
/// (LOAD-10).
#[derive(Clone, Debug, PartialEq)]
pub struct BladeSpread {
    blades: Propeller,
    profile: InflowProfile,
}

impl BladeSpread {
    /// For `blades` whose hover turns at `hover_rad_s` in `air`.
    ///
    /// # Errors
    ///
    /// As [`Propeller::inflow_profile`].
    pub fn new(blades: Propeller, hover_rad_s: f64, air: &Air) -> Result<Self, RotorError> {
        let profile = blades.inflow_profile(hover_rad_s, air)?;
        Ok(Self { blades, profile })
    }

    /// The loading of a disk that carries `thrust_n`, turning at `speed_rad_s` in the relative wind
    /// `wind` in `air`: the thrust gives the induced flow, and that flow the shape of the pressure.
    /// None for a push that these blades would not give there.
    #[must_use]
    pub fn at(
        &self,
        thrust_n: f64,
        speed_rad_s: f64,
        wind: RelativeWind,
        air: &Air,
    ) -> Option<DiskLoading> {
        let radius_m = self.blades.blade().radius_m();
        let uniform_m_s = momentum_induced_m_s(thrust_n, radius_m, air.density_kg_m3, wind);
        let through_m_s = wind.axial_m_s + uniform_m_s;
        let wake_m_s = libm::hypot(wind.edgewise_m_s, through_m_s) + through_m_s;
        let half_skew_tan = wind.edgewise_m_s / wake_m_s;
        let induced = InducedFlow {
            uniform_m_s,
            sine_m_s: 0.0,
            cosine_m_s: WAKE_SLOPE * half_skew_tan * uniform_m_s,
        };
        let inflow = Some((&self.profile, &induced));
        let own = self.blades.disk_loading(speed_rad_s, wind, air, inflow);
        own.ok()?.carrying(thrust_n)
    }
}

/// Adds `values` times `share` to ring `index` of `rings`.
fn add_scaled(rings: &mut Rings, index: usize, values: &[f64; AZIMUTHS], share: f64) {
    if let Some(ring) = rings.get_mut(index) {
        for (own, value) in ring.iter_mut().zip(values) {
            *own += share * value;
        }
    }
}

impl Propeller {
    /// The loading turning at `speed_rad_s` in the relative wind `wind` in `air`, in the induced
    /// flow `inflow` if that is a state, and otherwise in the one that the quasi-steady solve finds,
    /// Eqs. (LOAD-1) and (LOAD-2).
    ///
    /// # Errors
    ///
    /// As [`Propeller::solve_oblique`].
    pub fn disk_loading(
        &self,
        speed_rad_s: f64,
        wind: RelativeWind,
        air: &Air,
        inflow: Option<(&InflowProfile, &InducedFlow)>,
    ) -> Result<DiskLoading, RotorError> {
        let edge = self.edge(speed_rad_s, wind, air)?;
        let azimuths = Azimuths::new();
        let (along, flapping) = self.settled(&edge, &azimuths, inflow);
        let per_sector = f64::from(self.blade().blades()) / count(AZIMUTHS);
        let tip_m = self.blade().radius_m();
        let mut loading = DiskLoading {
            root_m: self.blade().root_ratio() * tip_m,
            tip_m,
            ..DiskLoading::default()
        };
        for (annulus, flow) in self.blade().annuli().zip(&along) {
            let (mut thrust_n, mut induced) = ([0.0; AZIMUTHS], [0.0; AZIMUTHS]);
            let slots = thrust_n.iter_mut().zip(&mut induced).zip(azimuths.pairs());
            for ((thrust, own), (sin, cos)) in slots {
                *own = flow.at(sin, cos);
                let (element_n, _, _) = self.element(annulus, &edge, *own, &flapping, (sin, cos));
                *thrust = per_sector * element_n;
            }
            loading.add(annulus, &thrust_n, &induced);
        }
        Ok(loading.over_areas())
    }

    /// The induced flow at every annulus and the flap angles in the flow of `edge`, as the loads'
    /// own solves have them.
    fn settled(
        &self,
        edge: &Edge,
        azimuths: &Azimuths,
        inflow: Option<(&InflowProfile, &InducedFlow)>,
    ) -> ([InducedFlow; MAX_ANNULI], Flapping) {
        if let Some((profile, induced)) = inflow {
            let along = self.spread(profile, induced);
            let flapping = self.flap_hinge().map_or_else(Flapping::default, |hinge| {
                self.flap_in(&hinge, edge, azimuths, &along).0
            });
            return (along, flapping);
        }
        if edge.edgewise_m_s <= 0.0 {
            let mut along = [InducedFlow::default(); MAX_ANNULI];
            for (slot, annulus) in along.iter_mut().zip(self.blade().annuli()) {
                *slot = InducedFlow::even(self.annulus_inflow(annulus, &edge.flow).0);
            }
            return (along, Flapping::default());
        }
        let flapping = self.flap_hinge().map_or_else(Flapping::default, |hinge| {
            self.flap(&hinge, edge, azimuths).0
        });
        let solved = self.disk(edge, azimuths, &flapping).induced_m_s;
        (solved.map(InducedFlow::even), flapping)
    }
}
