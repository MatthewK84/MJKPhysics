//! A rotor in oblique flow ([#22](https://github.com/MatthewK84/MJKPhysics/issues/22)),
//! Eqs. (ROTF-1) to (ROTF-7): the air meets the disk at an angle, with an edgewise component
//! in the plane of rotation as well as the axial one of Eq. (BEMT-4).
//!
//! Each annulus keeps one induced velocity, uniform around the azimuth, from Glauert's momentum
//! theory with the resultant velocity at the disk. The blade elements see the edgewise speed add
//! to the blade speed on the advancing side and subtract on the retreating side; their loads are
//! averaged over [`AZIMUTHS`] stations. The in-plane force that results opposes the edgewise
//! motion (the H-force) and, with flapping, has a side component and hub moments.

use core::f64::consts::PI;

use mjk_env::Air;

use super::RotorError;
use super::bemt::{Flow, Performance, Propeller, TIP_MACH_LIMIT, Validity, root};
use super::blade::{Annulus, MAX_ANNULI};
use super::dynamic_inflow::InducedFlow;
use super::flapping::{FlapHinge, Flapping, newton};

/// Azimuth stations over which the blade elements are averaged, Eq. (ROTF-4).
pub const AZIMUTHS: usize = 24;

/// The advance ratio `μ = V_x/ΩR` above which the result is flagged.
pub const ADVANCE_RATIO_LIMIT: f64 = 0.3;

/// Passes between the inflow and the flap angles, Eq. (ROTF-10).
pub const FLAP_PASSES: u32 = 4;

/// The largest change of a flap angle in the last pass that counts as converged, rad.
pub(super) const FLAP_TOLERANCE_RAD: f64 = 1e-6;

/// The air's velocity relative to a rotor's hub, in rotor axes: `z` along the thrust and `x`
/// along the hub's motion in the plane of rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RelativeWind {
    /// The hub's speed along its axis, m/s: positive in climb, as in [`Propeller::solve`].
    pub axial_m_s: f64,
    /// The hub's speed in the plane of rotation, m/s, not negative.
    pub edgewise_m_s: f64,
}

/// The sense of rotation about the thrust axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Spin {
    /// Counterclockwise seen from the thrust side: the advancing side is `−y`.
    CounterClockwise,
    /// Clockwise seen from the thrust side: the advancing side is `+y`.
    Clockwise,
}

/// Where the model's assumptions do not hold for one oblique solve. Results are still returned.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObliqueValidity {
    /// The axial solve's flags, Eq. (BEMT-16); the tip Mach number is the advancing tip's, and
    /// an annulus counts as out of the polar's rows if any of its azimuths is.
    pub axial: Validity,
    /// The advance ratio is above [`ADVANCE_RATIO_LIMIT`].
    pub advance_ratio_above_limit: bool,
    /// The flap angles still moved in the last pass between inflow and flapping.
    pub flapping_unconverged: bool,
    /// Tier 1 only: the advance ratio was outside the table, whose nearest end was used,
    /// Eq. (ROTT-3).
    pub outside_table: bool,
}

impl ObliqueValidity {
    /// True if no assumption was broken.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.axial.is_valid()
            && !self.advance_ratio_above_limit
            && !self.flapping_unconverged
            && !self.outside_table
    }
}

/// A rotor's loads in oblique flow, in rotor axes, Eqs. (ROTF-5), (ROTF-6) and (ROTF-11).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotorLoads {
    /// Thrust along `z`, N.
    pub thrust_n: f64,
    /// The H-force, in the plane along `−x`, against the edgewise motion, N.
    pub h_force_n: f64,
    /// The side force, in the plane along `+y`, N.
    pub side_force_n: f64,
    /// Torque the shaft must supply, N·m.
    pub torque_n_m: f64,
    /// Shaft power, W.
    pub power_w: f64,
    /// The hub's moment about `x` from the flap springs, N·m.
    pub roll_moment_n_m: f64,
    /// The hub's moment about `y` from the flap springs, N·m.
    pub pitch_moment_n_m: f64,
    /// The advance ratio `μ = V_x/ΩR`.
    pub advance_ratio: f64,
    /// The flap angles; zero for rigid blades.
    pub flapping: Flapping,
    /// What the model's assumptions say about this point.
    pub validity: ObliqueValidity,
}

/// The flow at one oblique solve.
#[derive(Clone, Copy, Debug)]
pub(super) struct Edge {
    pub(super) flow: Flow,
    pub(super) edgewise_m_s: f64,
}

/// The sines and cosines of the azimuth stations, from the trailing position.
#[derive(Clone, Copy, Debug)]
pub(super) struct Azimuths {
    sin: [f64; AZIMUTHS],
    cos: [f64; AZIMUTHS],
}

/// One annulus's loads per blade, averaged over azimuth, Eqs. (ROTF-4) and (ROTF-5).
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Ring {
    thrust_n: f64,
    drag_n: f64,
    h_force_n: f64,
    side_force_n: f64,
    /// The thrust's steady, cosine and sine harmonics, N.
    pub(super) harmonics: [f64; 3],
    reynolds_out_of_range: bool,
}

/// The whole disk's loads, and each annulus's induced velocity.
#[derive(Clone, Copy, Debug)]
pub(super) struct Disk {
    pub(super) thrust_n: f64,
    torque_n_m: f64,
    h_force_n: f64,
    side_force_n: f64,
    reynolds_out_of_range: u32,
    unbracketed: u32,
    pub(super) induced_m_s: [f64; MAX_ANNULI],
}

impl Azimuths {
    pub(super) fn new() -> Self {
        let mut azimuths = Self {
            sin: [0.0; AZIMUTHS],
            cos: [0.0; AZIMUTHS],
        };
        let step = 2.0 * PI / count(AZIMUTHS);
        for (index, (sin, cos)) in azimuths
            .sin
            .iter_mut()
            .zip(azimuths.cos.iter_mut())
            .enumerate()
        {
            let azimuth = step * count(index);
            *sin = libm::sin(azimuth);
            *cos = libm::cos(azimuth);
        }
        azimuths
    }

    pub(super) fn pairs(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.sin.iter().copied().zip(self.cos.iter().copied())
    }
}

impl Propeller {
    /// The loads turning at `speed_rad_s` in the relative wind `wind`, spinning `spin`, in `air`.
    /// With no edgewise speed the result is the axial solve's, [`Propeller::solve`], to the bit.
    ///
    /// # Errors
    ///
    /// A [`RotorError`] if the speed is not positive and finite, the axial velocity is not
    /// finite, or the edgewise speed is negative or not finite.
    pub fn solve_oblique(
        &self,
        speed_rad_s: f64,
        wind: RelativeWind,
        spin: Spin,
        air: &Air,
    ) -> Result<RotorLoads, RotorError> {
        let edge = self.edge(speed_rad_s, wind, air)?;
        if wind.edgewise_m_s <= 0.0 {
            let performance = self.solve(speed_rad_s, wind.axial_m_s, air)?;
            return Ok(self.axial_loads(&performance, &edge.flow));
        }
        Ok(self.edgewise_loads(&edge, spin, air))
    }

    /// The flow of one solve, or the error of an input it cannot use.
    pub(super) fn edge(
        &self,
        speed_rad_s: f64,
        wind: RelativeWind,
        air: &Air,
    ) -> Result<Edge, RotorError> {
        if !(wind.edgewise_m_s.is_finite() && wind.edgewise_m_s >= 0.0) {
            return Err(RotorError::Range {
                name: "the edgewise speed",
                range: "finite and not negative",
                value: wind.edgewise_m_s,
            });
        }
        if !(speed_rad_s.is_finite() && speed_rad_s > 0.0 && wind.axial_m_s.is_finite()) {
            // The axial solve names the input at fault.
            self.solve(speed_rad_s, wind.axial_m_s, air)?;
        }
        Ok(Edge {
            flow: Flow {
                speed_rad_s,
                axial_m_s: wind.axial_m_s,
                density_kg_m3: air.density_kg_m3,
                viscosity_pa_s: air.dynamic_viscosity_pa_s,
            },
            edgewise_m_s: wind.edgewise_m_s,
        })
    }

    /// With no edgewise speed: the axial solve's loads, Eq. (BEMT-5), and the coning its
    /// thrust drives, Eq. (ROTF-10) with the cyclic flap zero.
    fn axial_loads(&self, performance: &Performance, flow: &Flow) -> RotorLoads {
        let flapping = self.hinge.map_or_else(Flapping::default, |hinge| {
            let moment_n_m: f64 = self
                .blade
                .annuli()
                .map(|annulus| self.annulus(annulus, flow).0.thrust_n * annulus.radius_m)
                .sum();
            let blades = f64::from(self.blade.blades());
            let inertial_n_m = hinge.inertia_kg_m2(&self.blade) * square(flow.speed_rad_s);
            Flapping {
                coning_rad: moment_n_m / blades / (inertial_n_m * square(hinge.frequency_ratio())),
                ..Flapping::default()
            }
        });
        RotorLoads {
            thrust_n: performance.thrust_n,
            h_force_n: 0.0,
            side_force_n: 0.0,
            torque_n_m: performance.torque_n_m,
            power_w: performance.power_w,
            roll_moment_n_m: 0.0,
            pitch_moment_n_m: 0.0,
            advance_ratio: 0.0,
            flapping,
            validity: ObliqueValidity {
                axial: performance.validity,
                ..ObliqueValidity::default()
            },
        }
    }

    /// With edgewise speed: the inflow and, for flapping blades, the flap angles, then the loads.
    fn edgewise_loads(&self, edge: &Edge, spin: Spin, air: &Air) -> RotorLoads {
        let azimuths = Azimuths::new();
        let (flapping, converged) = self.hinge.map_or((Flapping::default(), true), |hinge| {
            self.flap(&hinge, edge, &azimuths)
        });
        let disk = self.disk(edge, &azimuths, &flapping);
        spun(self.loads(&disk, edge, flapping, converged, air), spin)
    }

    /// The flap angles, by [`FLAP_PASSES`] passes that solve the inflow with the angles held and
    /// then the angles with the inflow held, Eq. (ROTF-10); and whether they converged.
    pub(super) fn flap(
        &self,
        hinge: &FlapHinge,
        edge: &Edge,
        azimuths: &Azimuths,
    ) -> (Flapping, bool) {
        let inertial_n_m = hinge.inertia_kg_m2(&self.blade) * square(edge.flow.speed_rad_s);
        let mut flapping = Flapping::default();
        let mut change_rad = f64::INFINITY;
        // bound: FLAP_PASSES passes.
        for _ in 0..FLAP_PASSES {
            let solved = self.disk(edge, azimuths, &flapping).induced_m_s;
            let induced = solved.map(InducedFlow::even);
            let residual = |flap: &Flapping| {
                let moments = self.flap_moments(edge, azimuths, &induced, flap);
                hinge.residual(flap, moments, inertial_n_m)
            };
            let next = newton(flapping, &residual);
            change_rad = (next.coning_rad - flapping.coning_rad)
                .abs()
                .max((next.longitudinal_rad - flapping.longitudinal_rad).abs())
                .max((next.lateral_rad - flapping.lateral_rad).abs());
            flapping = next;
        }
        (flapping, change_rad <= FLAP_TOLERANCE_RAD)
    }

    /// One blade's aerodynamic flap moment harmonics about the hub, N·m, with each annulus's
    /// induced velocity held, Eq. (ROTF-10).
    pub(super) fn flap_moments(
        &self,
        edge: &Edge,
        azimuths: &Azimuths,
        along: &[InducedFlow; MAX_ANNULI],
        flapping: &Flapping,
    ) -> [f64; 3] {
        let mut moments = [0.0; 3];
        for (annulus, induced) in self.blade.annuli().zip(along) {
            let ring = self.ring(annulus, edge, azimuths, induced, flapping);
            for (moment, harmonic) in moments.iter_mut().zip(ring.harmonics) {
                *moment += harmonic * annulus.radius_m;
            }
        }
        moments
    }
}

impl Disk {
    pub(super) const fn empty() -> Self {
        Self {
            thrust_n: 0.0,
            torque_n_m: 0.0,
            h_force_n: 0.0,
            side_force_n: 0.0,
            reynolds_out_of_range: 0,
            unbracketed: 0,
            induced_m_s: [0.0; MAX_ANNULI],
        }
    }

    /// Adds one annulus's `ring` at `radius_m`, for `blades` blades, Eq. (ROTF-6).
    pub(super) fn add(&mut self, ring: &Ring, radius_m: f64, blades: f64) {
        self.thrust_n += blades * ring.thrust_n;
        self.torque_n_m += blades * ring.drag_n * radius_m;
        self.h_force_n += blades * ring.h_force_n;
        self.side_force_n += blades * ring.side_force_n;
        self.reynolds_out_of_range += u32::from(ring.reynolds_out_of_range);
    }
}

impl Propeller {
    /// Every annulus's induced velocity, with the flap angles held, and the disk's loads,
    /// Eqs. (ROTF-3) to (ROTF-6).
    pub(super) fn disk(&self, edge: &Edge, azimuths: &Azimuths, flapping: &Flapping) -> Disk {
        let blades = f64::from(self.blade.blades());
        let mut disk = Disk::empty();
        let mut solved = [0.0; MAX_ANNULI];
        for (annulus, slot) in self.blade.annuli().zip(solved.iter_mut()) {
            let residual = |induced_m_s: f64| {
                let ring = self.ring(
                    annulus,
                    edge,
                    azimuths,
                    &InducedFlow::even(induced_m_s),
                    flapping,
                );
                blades * ring.thrust_n - self.glauert(annulus, edge, induced_m_s)
            };
            let (induced_m_s, bracketed) = root(&residual, annulus.radius_m, &edge.flow);
            let induced = InducedFlow::even(induced_m_s);
            let ring = self.ring(annulus, edge, azimuths, &induced, flapping);
            *slot = induced_m_s;
            disk.add(&ring, annulus.radius_m, blades);
            disk.unbracketed += u32::from(!bracketed);
        }
        disk.induced_m_s = solved;
        disk
    }

    /// Glauert's momentum thrust of one annulus at `induced_m_s`, with Prandtl's losses at the
    /// mean inflow angle, Eq. (ROTF-3).
    fn glauert(&self, annulus: &Annulus, edge: &Edge, induced_m_s: f64) -> f64 {
        let normal_m_s = edge.flow.axial_m_s + induced_m_s;
        let tangential_m_s = edge.flow.speed_rad_s * annulus.radius_m;
        let sin = libm::sin(libm::atan2(normal_m_s, tangential_m_s));
        let resultant_m_s = (square(edge.edgewise_m_s) + square(normal_m_s)).sqrt();
        4.0 * PI
            * edge.flow.density_kg_m3
            * annulus.radius_m
            * annulus.width_m
            * self.loss(annulus.radius_m, sin)
            * resultant_m_s
            * induced_m_s
    }

    /// One annulus's loads per blade at `induced`, averaged over azimuth,
    /// Eqs. (ROTF-1), (ROTF-2), (ROTF-4) and (ROTF-5).
    pub(super) fn ring(
        &self,
        annulus: &Annulus,
        edge: &Edge,
        azimuths: &Azimuths,
        induced: &InducedFlow,
        flapping: &Flapping,
    ) -> Ring {
        let mut ring = Ring::default();
        for (sin, cos) in azimuths.pairs() {
            let (thrust_n, drag_n, outside) =
                self.element(annulus, edge, induced.at(sin, cos), flapping, (sin, cos));
            let flap_rad = flapping.angle(sin, cos);
            ring.thrust_n += thrust_n;
            ring.drag_n += drag_n;
            ring.h_force_n += drag_n * sin - thrust_n * flap_rad * cos;
            ring.side_force_n += drag_n * cos + thrust_n * flap_rad * sin;
            ring.harmonics = add(
                ring.harmonics,
                [thrust_n, 2.0 * thrust_n * cos, 2.0 * thrust_n * sin],
            );
            ring.reynolds_out_of_range |= outside;
        }
        let mean = 1.0 / count(AZIMUTHS);
        Ring {
            thrust_n: ring.thrust_n * mean,
            drag_n: ring.drag_n * mean,
            h_force_n: ring.h_force_n * mean,
            side_force_n: ring.side_force_n * mean,
            harmonics: ring.harmonics.map(|harmonic| harmonic * mean),
            reynolds_out_of_range: ring.reynolds_out_of_range,
        }
    }

    /// One blade element's thrust and in-plane drag at one azimuth, and whether its Reynolds
    /// number left the polar's rows, Eqs. (ROTF-1) and (ROTF-2).
    pub(super) fn element(
        &self,
        annulus: &Annulus,
        edge: &Edge,
        induced_m_s: f64,
        flapping: &Flapping,
        (sin, cos): (f64, f64),
    ) -> (f64, f64, bool) {
        let speed = edge.flow.speed_rad_s;
        let radius_m = annulus.radius_m;
        let tangential_m_s = speed * radius_m + edge.edgewise_m_s * sin;
        let normal_m_s = edge.flow.axial_m_s
            + induced_m_s
            + radius_m * speed * flapping.slope(sin, cos)
            + edge.edgewise_m_s * flapping.angle(sin, cos) * cos;
        let inflow_rad = libm::atan2(normal_m_s, tangential_m_s);
        let speed_sq = square(normal_m_s) + square(tangential_m_s);
        let reynolds =
            edge.flow.density_kg_m3 * speed_sq.sqrt() * annulus.chord_m / edge.flow.viscosity_pa_s;
        let section = self
            .polar
            .coefficients(annulus.twist_rad - inflow_rad, reynolds);
        let (sin_inflow, cos_inflow) = (libm::sin(inflow_rad), libm::cos(inflow_rad));
        let element = 0.5 * edge.flow.density_kg_m3 * speed_sq * annulus.chord_m * annulus.width_m;
        (
            element * (section.lift * cos_inflow - section.drag * sin_inflow),
            element * (section.lift * sin_inflow + section.drag * cos_inflow),
            section.reynolds_out_of_range,
        )
    }

    /// The disk's totals into loads, with the flap springs' hub moments and the validity flags,
    /// Eqs. (ROTF-6), (ROTF-7) and (ROTF-11).
    pub(super) fn loads(
        &self,
        disk: &Disk,
        edge: &Edge,
        flapping: Flapping,
        converged: bool,
        air: &Air,
    ) -> RotorLoads {
        let speed = edge.flow.speed_rad_s;
        let radius_m = self.blade.radius_m();
        let spring_n_m = self.hinge.map_or(0.0, |hinge| {
            let ratio_sq = square(hinge.frequency_ratio());
            hinge.inertia_kg_m2(&self.blade) * square(speed) * (ratio_sq - 1.0)
        });
        let half_blades = 0.5 * f64::from(self.blade.blades());
        let advance_ratio = edge.edgewise_m_s / (speed * radius_m);
        RotorLoads {
            thrust_n: disk.thrust_n,
            h_force_n: disk.h_force_n,
            side_force_n: disk.side_force_n,
            torque_n_m: disk.torque_n_m,
            power_w: disk.torque_n_m * speed,
            roll_moment_n_m: -half_blades * spring_n_m * flapping.lateral_rad,
            pitch_moment_n_m: half_blades * spring_n_m * flapping.longitudinal_rad,
            advance_ratio,
            flapping,
            validity: ObliqueValidity {
                axial: Validity {
                    vortex_ring_state: self.vortex_ring(disk.thrust_n, edge),
                    tip_mach_above_limit: self.tip_mach(edge, air) > TIP_MACH_LIMIT,
                    reynolds_out_of_range: disk.reynolds_out_of_range,
                    unbracketed: disk.unbracketed,
                },
                advance_ratio_above_limit: advance_ratio > ADVANCE_RATIO_LIMIT,
                flapping_unconverged: !converged,
                outside_table: false,
            },
        }
    }

    /// True in descent within the vortex-ring band, Eq. (BEMT-16).
    fn vortex_ring(&self, thrust_n: f64, edge: &Edge) -> bool {
        let radius_m = self.blade.radius_m();
        let disk_m2 = PI * radius_m * radius_m;
        let hover_m_s = (thrust_n.abs() / (2.0 * edge.flow.density_kg_m3 * disk_m2)).sqrt();
        edge.flow.axial_m_s < 0.0 && edge.flow.axial_m_s >= -2.0 * hover_m_s
    }

    /// The advancing tip's Mach number.
    fn tip_mach(&self, edge: &Edge, air: &Air) -> f64 {
        let advancing_m_s = edge.flow.speed_rad_s * self.blade.radius_m() + edge.edgewise_m_s;
        let speed_m_s = (square(advancing_m_s) + square(edge.flow.axial_m_s)).sqrt();
        let mach = speed_m_s / air.speed_of_sound_m_s;
        if mach.is_nan() { f64::INFINITY } else { mach }
    }
}

/// The loads of a counterclockwise rotor as those of one spinning `spin`.
pub(super) fn spun(loads: RotorLoads, spin: Spin) -> RotorLoads {
    match spin {
        Spin::CounterClockwise => loads,
        Spin::Clockwise => mirrored(loads),
    }
}

/// The loads of the mirror-image rotor, spinning the other way: `y` reversed.
fn mirrored(loads: RotorLoads) -> RotorLoads {
    RotorLoads {
        side_force_n: -loads.side_force_n,
        roll_moment_n_m: -loads.roll_moment_n_m,
        flapping: Flapping {
            lateral_rad: -loads.flapping.lateral_rad,
            ..loads.flapping
        },
        ..loads
    }
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    [a0 + b0, a1 + b1, a2 + b2]
}

fn count(n: usize) -> f64 {
    super::airfoil::count(n)
}

fn square(value: f64) -> f64 {
    value * value
}
