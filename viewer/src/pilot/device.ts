/** Gamepads and radios, as the browser's Gamepad API gives them. */
import { DEFAULT_RATES, plainSticks } from './settings.ts';
import type { PilotSettings } from './settings.ts';

/** What a device reports at one moment. */
export interface DeviceState {
  readonly axes: readonly number[];
  readonly buttons: readonly boolean[];
}

/** The parts of the browser's `Gamepad` that the viewer reads. */
export interface Pad {
  readonly id: string;
  readonly index: number;
  /** `standard` for a gamepad whose sticks and buttons the browser knows. */
  readonly mapping: string;
  readonly connected: boolean;
  readonly axes: readonly number[];
  readonly buttons: readonly { readonly pressed: boolean }[];
}

/**
 * A gamepad the browser knows: throttle and yaw on the left stick, pitch and roll on the right. Its
 * vertical axes grow downward. The top button of the four on the right goes to the next mode.
 */
const GAMEPAD: PilotSettings = {
  sticks: plainSticks({ yaw: 0, throttle: 1, roll: 2, pitch: 3 }, ['throttle'], {
    deadband: 0.08,
    expo: 0.3,
  }),
  ratesDegS: DEFAULT_RATES,
  modeInput: { kind: 'button', index: 3 },
};

/**
 * Any other device is taken for a radio that sends aileron, elevator, throttle and rudder on its
 * first four channels, a common order. Its elevator is taken to grow forward.
 * A radio shapes its sticks itself.
 */
const RADIO: PilotSettings = {
  sticks: plainSticks({ roll: 0, pitch: 1, throttle: 2, yaw: 3 }, ['pitch'], {
    deadband: 0.02,
    expo: 0,
  }),
  ratesDegS: DEFAULT_RATES,
  modeInput: { kind: 'none' },
};

/** The settings to begin with for `pad`. */
export function usualSettings(pad: Pad): PilotSettings {
  return pad.mapping === 'standard' ? GAMEPAD : RADIO;
}

/** What `pad` reports now. */
export function stateOf(pad: Pad): DeviceState {
  return { axes: pad.axes, buttons: pad.buttons.map(({ pressed }) => pressed) };
}

/** The name of `pad` without the numbers that browsers add. */
export function nameOf({ id }: Pad): string {
  const name = id
    .replace(/\s*\(.*\)\s*$/, '')
    .replace(/^[0-9a-f]{4}-[0-9a-f]{4}-/i, '')
    .trim();
  return name === '' ? 'Game controller' : name;
}
