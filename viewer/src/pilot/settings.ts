/** How one device's numbers become a pilot's sticks and modes, and how that is kept. */
import type { PilotMode } from '../engine.ts';
import type { Feel, Range } from './shape.ts';
import { STICKS, eachStick, modeCalled } from './sticks.ts';
import type { StickName } from './sticks.ts';

/** One stick: which of the device's axes it is, and how it answers. */
export interface StickSettings extends Range, Feel {
  /** The axis's number, from 0. */
  readonly axis: number;
  readonly reversed: boolean;
}

/** The modes of a switch's low, middle and high positions. */
export type SwitchModes = readonly [low: PilotMode, middle: PilotMode, high: PilotMode];

/** What on the device changes the mode: a button goes to the next one, a switch to its own. */
export type ModeInput =
  | { readonly kind: 'none' }
  | { readonly kind: 'button'; readonly index: number }
  | { readonly kind: 'switch'; readonly index: number; readonly modes: SwitchModes };

export interface PilotSettings {
  readonly sticks: Readonly<Record<StickName, StickSettings>>;
  /** Body rates at full stick in acro, in degrees a second. */
  readonly ratesDegS: { readonly roll: number; readonly pitch: number; readonly yaw: number };
  readonly modeInput: ModeInput;
}

export const DEFAULT_RATES = { roll: 200, pitch: 200, yaw: 100 } as const;
export const DEFAULT_SWITCH: SwitchModes = ['angle', 'altitude', 'position'];
/** The widest deadband. */
export const MOST_DEADBAND = 0.5;
/** The fastest acro rate the engine takes, in degrees a second. */
export const MOST_RATE_DEG_S = 2000;
/** More axes or buttons than any device has. */
const MOST_INPUTS = 128;

/** Sticks on the axes `axes`, reversed where `reversed` names them, all with the same `feel`. */
export function plainSticks(
  axes: Readonly<Record<StickName, number>>,
  reversed: readonly StickName[],
  feel: Feel,
): PilotSettings['sticks'] {
  return eachStick((name) => ({
    axis: axes[name],
    reversed: reversed.includes(name),
    low: -1,
    center: 0,
    high: 1,
    ...feel,
  }));
}

type Fields = Readonly<Record<string, unknown>>;

function isFields(value: unknown): value is Fields {
  return typeof value === 'object' && value !== null;
}

/** `value` if it is a number from `low` to `high`. Throws otherwise. */
function within(value: unknown, low: number, high: number): number {
  if (typeof value !== 'number' || !(value >= low && value <= high)) {
    throw new RangeError(`${String(value)} is not a number from ${String(low)} to ${String(high)}`);
  }
  return value;
}

function inputNumber(value: unknown): number {
  const index = within(value, 0, MOST_INPUTS);
  if (!Number.isInteger(index)) {
    throw new RangeError(`${String(index)} is not a whole number`);
  }
  return index;
}

function fieldsOf(value: unknown): Fields {
  if (!isFields(value)) {
    throw new TypeError('a part of the settings is missing');
  }
  return value;
}

function readStick(value: unknown): StickSettings {
  const { axis, reversed, low, center, high, deadband, expo } = fieldsOf(value);
  const middle = within(center, -1, 1);
  return {
    axis: inputNumber(axis),
    reversed: reversed === true,
    low: within(low, -1, middle),
    center: middle,
    high: within(high, middle, 1),
    deadband: within(deadband, 0, MOST_DEADBAND),
    expo: within(expo, 0, 1),
  };
}

function readMode(value: unknown): PilotMode {
  const mode = modeCalled(value);
  if (mode === undefined) {
    throw new RangeError(`there is no mode called ${String(value)}`);
  }
  return mode;
}

function readModeInput(value: unknown): ModeInput {
  const { kind, index, modes } = fieldsOf(value);
  if (kind === 'button') {
    return { kind, index: inputNumber(index) };
  }
  if (kind === 'switch') {
    const { 0: low, 1: middle, 2: high } = fieldsOf(modes);
    return {
      kind,
      index: inputNumber(index),
      modes: [readMode(low), readMode(middle), readMode(high)],
    };
  }
  return { kind: 'none' };
}

/** Settings from their JSON. Throws if anything in it makes no sense. */
export function parseSettings(text: string): PilotSettings {
  const { sticks, ratesDegS, modeInput } = fieldsOf(JSON.parse(text));
  const [stickFields, rates] = [fieldsOf(sticks), fieldsOf(ratesDegS)];
  const rate = (name: string): number => within(rates[name], 0, MOST_RATE_DEG_S);
  return {
    sticks: eachStick((name) => readStick(stickFields[name])),
    ratesDegS: { roll: rate('roll'), pitch: rate('pitch'), yaw: rate('yaw') },
    modeInput: readModeInput(modeInput),
  };
}

/** Where settings are kept: the browser's own storage, or a map in a test. */
export interface Shelf {
  getItem(key: string): string | null;
  setItem(key: string, text: string): void;
}

function keyOf(device: string): string {
  return `mjk-viewer.pilot.${device}`;
}

/**
 * The settings kept for the device called `device`, or `usual` if there are none, they cannot be
 * read, or the browser keeps nothing for this page.
 */
export function loadSettings(shelf: Shelf, device: string, usual: PilotSettings): PilotSettings {
  try {
    const text = shelf.getItem(keyOf(device));
    return text === null ? usual : parseSettings(text);
  } catch {
    return usual;
  }
}

/** Keeps `settings` for the device called `device`. Returns whether the browser did. */
export function saveSettings(shelf: Shelf, device: string, settings: PilotSettings): boolean {
  try {
    shelf.setItem(keyOf(device), JSON.stringify(settings));
    return true;
  } catch {
    return false;
  }
}

/** `settings` with `change` made to the stick called `name`. */
export function withStick(
  settings: PilotSettings,
  name: StickName,
  change: Partial<StickSettings>,
): PilotSettings {
  const sticks = { ...settings.sticks, [name]: { ...settings.sticks[name], ...change } };
  return { ...settings, sticks };
}

/** Every stick with its settings, in order. */
export function stickEntries(
  settings: PilotSettings,
): readonly (readonly [StickName, StickSettings])[] {
  return STICKS.map((name) => [name, settings.sticks[name]]);
}
