//! A pilot at the sticks of a fixed-wing aircraft, Eqs. (FWC-7) and (FWC-8): stabilized, where
//! the sticks set the attitude, and fly-by-wire, where they turn it and it stays.

use super::loops::{AttitudeDemand, WingGains, WingLimits, WingState};
use crate::multirotor::{PilotError, Sticks};

/// How far the attitude held in fly-by-wire may lead the aircraft's own, rad.
pub const MAX_LEAD_RAD: f64 = 0.35;

/// The most rudder or sideslip the yaw stick asks for, rad.
const FULL_YAW_RAD: f64 = 0.2;

/// What the pilot asks for, and in which mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WingPilotCommand {
    /// The sticks set bank, pitch, rudder and throttle; released, the aircraft flies its trim.
    Stabilized(Sticks),
    /// The sticks set roll and pitch rates, sideslip and throttle; released, the attitude stays.
    FlyByWire(Sticks),
}

impl WingPilotCommand {
    /// The sticks.
    #[must_use]
    pub const fn sticks(&self) -> &Sticks {
        match self {
            Self::Stabilized(sticks) | Self::FlyByWire(sticks) => sticks,
        }
    }

    /// Checks every stick.
    ///
    /// # Errors
    ///
    /// A [`PilotError`] naming the first stick that is out of range or not a number.
    pub fn check(&self) -> Result<(), PilotError> {
        let sticks = self.sticks();
        let named = [
            ("roll", sticks.roll),
            ("pitch", sticks.pitch),
            ("yaw", sticks.yaw),
            ("throttle", sticks.throttle),
        ];
        let odd = named
            .iter()
            .find(|(_, value)| !(-1.0..=1.0).contains(value));
        odd.map_or(Ok(()), |(axis, value)| {
            Err(PilotError {
                axis,
                value: *value,
                limit: 1.0,
            })
        })
    }
}

/// The pilot, with the attitude fly-by-wire holds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WingPilot {
    command: WingPilotCommand,
    /// Roll and pitch held, rad; none until fly-by-wire starts from the aircraft's own.
    held: Option<[f64; 2]>,
}

/// The share of `full` on the side `stick` is on: `up` for more than zero, else `down`.
fn share(stick: f64, up: f64, down: f64) -> f64 {
    stick.max(0.0) * up - stick.min(0.0) * down
}

/// `held` moved by `step`, no further than [`MAX_LEAD_RAD`] from `now` and within its limits.
fn led(held: f64, step: f64, now: f64, (low, high): (f64, f64)) -> f64 {
    let near = (held + step).clamp(now - MAX_LEAD_RAD, now + MAX_LEAD_RAD);
    near.clamp(low, high)
}

impl WingPilot {
    /// A pilot asking for `command`.
    #[must_use]
    pub const fn new(command: WingPilotCommand) -> Self {
        Self {
            command,
            held: None,
        }
    }

    /// Asks for `command` from now on. Fly-by-wire goes on from the attitude it held, or, after
    /// another mode, from the aircraft's own.
    pub const fn ask(&mut self, command: WingPilotCommand) {
        self.command = command;
    }

    /// What was last asked for.
    #[must_use]
    pub const fn command(&self) -> &WingPilotCommand {
        &self.command
    }

    /// The attitude to hold for the next `dt_s`, Eqs. (FWC-7) and (FWC-8).
    pub fn demand(&mut self, state: &WingState, gains: &WingGains, dt_s: f64) -> AttitudeDemand {
        let sticks = *self.command.sticks();
        let trim = gains.trim.throttle;
        let throttle = trim + share(sticks.throttle, 1.0 - trim, -trim);
        let yaw = sticks.yaw * FULL_YAW_RAD;
        let WingLimits {
            max_bank_rad,
            max_pitch_rad,
            min_pitch_rad,
            ..
        } = gains.limits;
        if matches!(self.command, WingPilotCommand::Stabilized(_)) {
            self.held = None;
            let level = gains.trim_pitch_rad;
            let nose = share(sticks.pitch, max_pitch_rad - level, min_pitch_rad - level);
            return AttitudeDemand {
                roll_rad: sticks.roll * max_bank_rad,
                pitch_rad: level + nose,
                sideslip_rad: 0.0,
                // Right stick yaws right, which is a rudder to the right.
                rudder_rad: -yaw,
                throttle,
            };
        }
        let [roll, pitch] = self.held.unwrap_or([state.roll_rad, state.pitch_rad]);
        let bank = (-max_bank_rad, max_bank_rad);
        let nose = (min_pitch_rad, max_pitch_rad);
        let rolled = sticks.roll * gains.roll.max_rate_rad_s * dt_s;
        let pitched = sticks.pitch * gains.pitch.max_rate_rad_s * dt_s;
        let roll_rad = led(roll, rolled, state.roll_rad, bank);
        let pitch_rad = led(pitch, pitched, state.pitch_rad, nose);
        self.held = Some([roll_rad, pitch_rad]);
        AttitudeDemand {
            roll_rad,
            pitch_rad,
            // The nose to the right of the wind has it from the left.
            sideslip_rad: -yaw,
            rudder_rad: 0.0,
            throttle,
        }
    }
}
