/** A pilot's sticks and modes, by name. */
import type { PilotMode } from '../engine.ts';

export const STICKS = ['roll', 'pitch', 'yaw', 'throttle'] as const;

export type StickName = (typeof STICKS)[number];

/** Every stick from −1 to 1, 0 when released: right, back and up are positive. */
export type Sticks = Readonly<Record<StickName, number>>;

/** The modes, from the one that helps most to the one that helps least. */
export const MODES: readonly PilotMode[] = ['position', 'altitude', 'angle', 'acro'];

/** What the page calls each mode. */
export const MODE_NAMES: Readonly<Record<PilotMode, string>> = {
  position: 'Position',
  altitude: 'Altitude',
  angle: 'Angle',
  acro: 'Acro',
};

/** The mode after `mode`, and the first after the last. */
export function nextMode(mode: PilotMode): PilotMode {
  return MODES[(MODES.indexOf(mode) + 1) % MODES.length] ?? 'position';
}

/** The mode called `name`, if there is one. */
export function modeCalled(name: unknown): PilotMode | undefined {
  return MODES.find((mode) => mode === name);
}

/** One value for each stick. */
export function eachStick<T>(valueOf: (name: StickName) => T): Record<StickName, T> {
  return {
    roll: valueOf('roll'),
    pitch: valueOf('pitch'),
    yaw: valueOf('yaw'),
    throttle: valueOf('throttle'),
  };
}
