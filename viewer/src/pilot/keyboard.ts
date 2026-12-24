/** The keyboard as a device with four sticks, which move while a key is held. */
import { DEFAULT_RATES, plainSticks } from './settings.ts';
import type { PilotSettings } from './settings.ts';
import type { DeviceState } from './device.ts';
import { STICKS } from './sticks.ts';
import type { StickName } from './sticks.ts';

/** Keys by their place on the keyboard, whatever is printed on them. */
const KEYS: ReadonlyMap<string, readonly [StickName, 1 | -1]> = new Map([
  ['KeyW', ['throttle', 1]],
  ['KeyS', ['throttle', -1]],
  ['KeyD', ['yaw', 1]],
  ['KeyA', ['yaw', -1]],
  ['ArrowRight', ['roll', 1]],
  ['ArrowLeft', ['roll', -1]],
  ['ArrowDown', ['pitch', 1]],
  ['ArrowUp', ['pitch', -1]],
]);

/** The key that goes to the next mode, whatever the device. */
export const MODE_KEY = 'KeyM';

/** How fast a held key moves its stick, and how fast it comes back, in full travels a second. */
const OUT_PER_S = 3;
const BACK_PER_S = 6;
/** After a longer wait than this between two readings, in seconds, the sticks don't leap. */
const LONGEST_STEP_S = 0.1;

export const KEYBOARD_SETTINGS: PilotSettings = {
  sticks: plainSticks({ roll: 0, pitch: 1, yaw: 2, throttle: 3 }, [], { deadband: 0, expo: 0 }),
  ratesDegS: DEFAULT_RATES,
  modeInput: { kind: 'none' },
};

/** True if `code` moves a stick. */
export function isStickKey(code: string): boolean {
  return KEYS.has(code);
}

/** Where the `held` keys push the stick called `name`: −1, 0 or 1. */
function push(name: StickName, held: ReadonlySet<string>): number {
  return [...held].reduce((sum, code) => {
    const [stick, way] = KEYS.get(code) ?? [undefined, 0];
    return stick === name ? sum + way : sum;
  }, 0);
}

/** The stick at `from` after `dtS`, pushed to `goal`. */
function moved(from: number, goal: number, dtS: number): number {
  const outward = goal * from >= 0 && goal !== 0;
  const most = (outward ? OUT_PER_S : BACK_PER_S) * Math.min(dtS, LONGEST_STEP_S);
  return from + Math.min(Math.max(goal - from, -most), most);
}

/** The sticks that the keys move. */
export class KeyboardSticks {
  #axes: readonly number[] = STICKS.map(() => 0);

  /** The sticks after `dtS` seconds with the `held` keys down. */
  step(held: ReadonlySet<string>, dtS: number): DeviceState {
    this.#axes = STICKS.map((name, index) => moved(this.#axes[index] ?? 0, push(name, held), dtS));
    return { axes: this.#axes, buttons: [] };
  }
}
