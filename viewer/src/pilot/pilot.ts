/** From what a device reports to what the engine is asked for. */
import type { PilotCommand, PilotMode } from '../engine.ts';
import type { DeviceState } from './device.ts';
import type { PilotSettings, StickSettings } from './settings.ts';
import { calibrated, shaped } from './shape.ts';

import { eachStick, nextMode } from './sticks.ts';
import type { Sticks } from './sticks.ts';

/** Stop, and hold the place: what the vehicle is asked for when the pilot's input is lost. */
export const HOLD: PilotCommand = { mode: 'position', roll: 0, pitch: 0, yaw: 0, throttle: 0 };

/** The mode, and what its button or switch did last. */
export interface ModeState {
  readonly mode: PilotMode;
  readonly pressed: boolean;
  /** The position of the switch: 0, 1 or 2 from low to high; none before the first reading. */
  readonly position: 0 | 1 | 2 | undefined;
}

/** A pilot who has just taken over holds the place. A button held already counts only when pressed again. */
export const TAKING_OVER: ModeState = { mode: 'position', pressed: true, position: undefined };

/** Which third of its travel a switch is in. */
function positionOf(value: number): 0 | 1 | 2 {
  if (value < -1 / 3) {
    return 0;
  }
  return value > 1 / 3 ? 2 : 1;
}

/** The mode after the device is read once more. */
export function readMode(
  state: ModeState,
  { modeInput }: PilotSettings,
  { axes, buttons }: DeviceState,
): ModeState {
  switch (modeInput.kind) {
    case 'none':
      return state;
    case 'button': {
      const pressed = buttons[modeInput.index] ?? false;
      const mode = pressed && !state.pressed ? nextMode(state.mode) : state.mode;
      return { ...state, mode, pressed };
    }
    case 'switch': {
      const position = positionOf(axes[modeInput.index] ?? 0);
      // Only a switch that moves changes the mode, so that the key M still can.
      const mode = position === state.position ? state.mode : modeInput.modes[position];
      return { ...state, mode, position };
    }
  }
}

function stickAt(stick: StickSettings, axes: readonly number[]): number {
  const value = calibrated(axes[stick.axis] ?? stick.center, stick);
  // Adding 0 turns −0 into 0.
  return shaped(stick.reversed ? -value : value, stick) + 0;
}

/** Where the sticks are. */
export function readSticks({ sticks }: PilotSettings, { axes }: DeviceState): Sticks {
  return eachStick((name) => stickAt(sticks[name], axes));
}

/** What `sticks` ask for in `mode`. */
export function commandFor(
  mode: PilotMode,
  sticks: Sticks,
  { ratesDegS }: PilotSettings,
): PilotCommand {
  if (mode !== 'acro') {
    return { mode, ...sticks };
  }
  const rate = (name: 'roll' | 'pitch' | 'yaw'): number =>
    (sticks[name] * ratesDegS[name] * Math.PI) / 180;
  return {
    mode,
    roll: rate('roll'),
    pitch: rate('pitch'),
    yaw: rate('yaw'),
    throttle: sticks.throttle,
  };
}

/** True if both ask for the same. */
export function sameCommand(one: PilotCommand, other: PilotCommand): boolean {
  return (
    one.mode === other.mode &&
    one.roll === other.roll &&
    one.pitch === other.pitch &&
    one.yaw === other.yaw &&
    one.throttle === other.throttle
  );
}
