//! A battery driving rotors through their ESCs
//! ([#20](https://github.com/MatthewK84/MJKPhysics/issues/20)), Eqs. (BAT-6) to (BAT-8).
//!
//! The pack's terminal voltage is every ESC's supply voltage, and the current the motors draw
//! sets that voltage, so the two are solved together in every stage of the integrator: the
//! voltage sags under load as it would on the bench. When the voltage per cell falls below the
//! cutoff, the pack disconnects for the rest of the run and each motor coasts or brakes as its
//! ESC does at zero supply.

use std::ops::{Add, Mul};

use mjk_dynamics::{Coordinates, LieSystem, System};
use mjk_math::{StateHash, StateHasher};

use super::battery::{BatteryState, Pack};
use super::motor::{Drive, DriveInput, MotorModel};
use super::system::{LoadTorque, MotorSpeed};

/// Bisection steps when solving for the bus voltage. Each halves the bracket, so 64 shrink a
/// bracket up to 10 kV wide to under 10⁻¹⁵ V, the spacing of doubles near a few volts: the
/// result is the root to the last bit, and a fixed count keeps every step's cost the same.
const BISECTIONS: u32 = 64;

/// A rotor on the bus: its motor, its load, and its ESC's output held for the step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BusRotor<L: LoadTorque> {
    /// The motor.
    pub motor: MotorModel,
    /// The load.
    pub load: L,
    /// The ESC's duty cycle, from 0 to 1, held for the step.
    pub duty: f64,
    /// Braking and current limit.
    pub drive: Drive,
}

impl<L: LoadTorque> BusRotor<L> {
    /// The current this rotor draws from a bus at `bus_v`, Eq. (MOT-10): `d·i` through a
    /// lossless ESC. The lag tier has no electrical model, so it has no current.
    #[must_use]
    pub fn supply_current_a(&self, speed_rad_s: f64, bus_v: f64) -> Option<f64> {
        match &self.motor {
            MotorModel::Dc(motor) => {
                Some(self.duty * motor.current_a(speed_rad_s, self.duty * bus_v, self.drive))
            }
            MotorModel::Lag(_) => None,
        }
    }

    fn acceleration(&self, speed_rad_s: f64, bus_v: f64) -> f64 {
        let input = DriveInput {
            duty: self.duty,
            supply_v: bus_v,
            drive: self.drive,
        };
        let load = self.load.torque_n_m(speed_rad_s);
        self.motor.acceleration(speed_rad_s, &input, load)
    }
}

/// The state of a battery and `N` rotors; the same type holds its rate of change.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PowerState<const N: usize> {
    /// The battery.
    pub battery: BatteryState,
    /// Each rotor's speed.
    pub speeds: [MotorSpeed; N],
}

impl<const N: usize> Default for PowerState<N> {
    fn default() -> Self {
        Self {
            battery: BatteryState::default(),
            speeds: [MotorSpeed::default(); N],
        }
    }
}

impl<const N: usize> Add for PowerState<N> {
    type Output = Self;
    fn add(mut self, rhs: Self) -> Self {
        self.battery = self.battery + rhs.battery;
        for (speed, other) in self.speeds.iter_mut().zip(rhs.speeds) {
            *speed = *speed + other;
        }
        self
    }
}

impl<const N: usize> Mul<f64> for PowerState<N> {
    type Output = Self;
    fn mul(self, rhs: f64) -> Self {
        Self {
            battery: self.battery * rhs,
            speeds: self.speeds.map(|speed| speed * rhs),
        }
    }
}

impl<const N: usize> Coordinates for PowerState<N> {
    fn positions(self) -> Self {
        Self::default()
    }

    fn velocities(self) -> Self {
        self
    }

    fn project(self) -> Self {
        Self {
            battery: self.battery.project(),
            speeds: self.speeds.map(MotorSpeed::project),
        }
    }
}

impl<const N: usize> StateHash for PowerState<N> {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.battery.hash_state(hasher);
        self.speeds.hash_state(hasher);
    }
}

/// The bus at one instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bus {
    /// The pack's terminal voltage, the ESCs' supply, V.
    pub voltage_v: f64,
    /// The current the pack delivers, A; negative while braking motors return energy.
    pub current_a: f64,
}

/// The pack falling below its cutoff voltage.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutoffEvent {
    /// When it was seen, s.
    pub time_s: f64,
    /// The voltage per cell then, V.
    pub cell_voltage_v: f64,
}

impl StateHash for CutoffEvent {
    fn hash_state(&self, hasher: &mut StateHasher) {
        self.time_s.hash_state(hasher);
        self.cell_voltage_v.hash_state(hasher);
    }
}

/// A pack driving `N` rotors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PowerSystem<L: LoadTorque, const N: usize> {
    pack: Pack,
    /// The rotors; their duty cycles are the inputs a model updates between steps.
    pub rotors: [BusRotor<L>; N],
    cutoff: Option<CutoffEvent>,
    /// True once the pack is gone.
    is_unplugged: bool,
}

impl<L: LoadTorque, const N: usize> PowerSystem<L, N> {
    /// `pack` driving `rotors`, connected.
    #[must_use]
    pub const fn new(pack: Pack, rotors: [BusRotor<L>; N]) -> Self {
        Self {
            pack,
            rotors,
            cutoff: None,
            is_unplugged: false,
        }
    }

    /// Takes the pack away for the rest of the run, as when it falls off.
    pub const fn unplug(&mut self) {
        self.is_unplugged = true;
    }

    /// Takes the voltage of `failed` more cells from the pack for the rest of the run, as
    /// [`Pack::fail_cells`].
    pub const fn fail_cells(&mut self, failed: u32) {
        self.pack.fail_cells(failed);
    }

    /// The pack.
    #[must_use]
    pub const fn pack(&self) -> &Pack {
        &self.pack
    }

    /// The cutoff, once it has happened: the pack is then disconnected for the rest of the run.
    #[must_use]
    pub const fn cutoff(&self) -> Option<CutoffEvent> {
        self.cutoff
    }

    /// True until the cutoff, or until the pack is taken away.
    #[must_use]
    pub const fn connected(&self) -> bool {
        self.cutoff.is_none() && !self.is_unplugged
    }

    /// The current every rotor together draws from a bus at `bus_v`, A.
    fn load_current_a(&self, speeds: &[MotorSpeed; N], bus_v: f64) -> f64 {
        self.rotors
            .iter()
            .zip(speeds)
            .map(|(rotor, speed)| {
                rotor
                    .supply_current_a(speed.speed_rad_s, bus_v)
                    .unwrap_or(0.0)
            })
            .sum()
    }

    /// The bus voltage and current in state `y`, Eqs. (BAT-6) and (BAT-7): the root of
    /// `V + R·I(V) − E`, which rises strictly with `V` because each motor's current does not
    /// fall as its voltage rises. Bisection finds it in the bracket of Eq. (BAT-7), to the last
    /// bit, in a fixed number of steps; a NaN anywhere comes through as a NaN. A disconnected
    /// pack gives 0 V and 0 A.
    #[must_use]
    pub fn bus(&self, y: &PowerState<N>) -> Bus {
        if !self.connected() {
            return Bus {
                voltage_v: 0.0,
                current_a: 0.0,
            };
        }
        let source_v = self.pack.source_v(&y.battery);
        let resistance = self.pack.resistance_ohm();
        let residual = |voltage_v: f64| {
            voltage_v + resistance * self.load_current_a(&y.speeds, voltage_v) - source_v
        };
        // Eq. (BAT-7): the root lies between E and E − R·I(E).
        let other = source_v - resistance * self.load_current_a(&y.speeds, source_v);
        let mut low = source_v.min(other);
        let mut high = source_v.max(other);
        for _ in 0..BISECTIONS {
            let middle = 0.5 * (low + high);
            if residual(middle) < 0.0 {
                low = middle;
            } else {
                high = middle;
            }
        }
        let voltage_v = 0.5 * (low + high);
        Bus {
            voltage_v,
            current_a: self.load_current_a(&y.speeds, voltage_v),
        }
    }

    /// Checks the cutoff at time `time_s` in state `y`, Eq. (BAT-8). The first time the voltage
    /// per cell is below the cutoff, the pack disconnects and the event is returned; it stays
    /// disconnected, so later calls return `None`. Called once per step, by the model.
    pub fn check_cutoff(&mut self, time_s: f64, y: &PowerState<N>) -> Option<CutoffEvent> {
        let cutoff_v = self.pack.cell().cutoff_v()?;
        if !self.connected() {
            return None;
        }
        let cell_voltage_v = self.bus(y).voltage_v / f64::from(self.pack.cells());
        if cell_voltage_v >= cutoff_v {
            return None;
        }
        let event = CutoffEvent {
            time_s,
            cell_voltage_v,
        };
        self.cutoff = Some(event);
        Some(event)
    }
}

impl<L: LoadTorque, const N: usize> StateHash for PowerSystem<L, N> {
    /// The held duty cycles and the cutoff: the inputs and the latch that change what follows.
    fn hash_state(&self, hasher: &mut StateHasher) {
        for rotor in &self.rotors {
            rotor.duty.hash_state(hasher);
        }
        u32::from(self.connected()).hash_state(hasher);
        if let Some(event) = &self.cutoff {
            event.hash_state(hasher);
        }
    }
}

impl<L: LoadTorque, const N: usize> System for PowerSystem<L, N> {
    type Coordinates = PowerState<N>;

    fn rate(&self, _: f64, y: &PowerState<N>) -> PowerState<N> {
        let bus = self.bus(y);
        let mut rate = PowerState {
            battery: self.pack.rate(&y.battery, bus.current_a),
            speeds: y.speeds,
        };
        for ((speed, rotor), now) in rate.speeds.iter_mut().zip(&self.rotors).zip(&y.speeds) {
            speed.speed_rad_s = rotor.acceleration(now.speed_rad_s, bus.voltage_v);
        }
        rate
    }
}

impl<L: LoadTorque, const N: usize> LieSystem for PowerSystem<L, N> {
    type Tangent = PowerState<N>;

    fn retract(&self, base: &PowerState<N>, u: &PowerState<N>) -> PowerState<N> {
        *base + *u
    }

    fn tangent_rate(&self, time_s: f64, base: &PowerState<N>, u: &PowerState<N>) -> PowerState<N> {
        self.rate(time_s, &self.retract(base, u))
    }
}
