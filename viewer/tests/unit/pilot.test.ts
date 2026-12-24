/** From a device's numbers to a pilot's commands (#39). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Calibration } from '../../src/pilot/calibration.ts';
import { nameOf, stateOf, usualSettings } from '../../src/pilot/device.ts';
import type { Pad } from '../../src/pilot/device.ts';
import { KEYBOARD_SETTINGS, KeyboardSticks } from '../../src/pilot/keyboard.ts';
import {
  TAKING_OVER,
  commandFor,
  readMode,
  readSticks,
  sameCommand,
} from '../../src/pilot/pilot.ts';
import type { ModeState } from '../../src/pilot/pilot.ts';
import { loadSettings, parseSettings, saveSettings, withStick } from '../../src/pilot/settings.ts';
import type { PilotSettings, Shelf } from '../../src/pilot/settings.ts';
import { calibrated, shaped } from '../../src/pilot/shape.ts';
import { MODES, nextMode } from '../../src/pilot/sticks.ts';

const RELEASED = { roll: 0, pitch: 0, yaw: 0, throttle: 0 };

function pad(mapping: string, axes: readonly number[], pressed: readonly number[] = []): Pad {
  const buttons = Array.from({ length: 17 }, (_, index) => ({ pressed: pressed.includes(index) }));
  return { id: 'Pad', index: 0, mapping, connected: true, axes, buttons };
}

function near(found: number, wanted: number): void {
  assert.ok(Math.abs(found - wanted) < 1e-12, `${String(found)}, not ${String(wanted)}`);
}

void test('calibration maps each side of the travel to its own full stick', () => {
  const range = { low: -0.8, center: 0.1, high: 0.6 };
  const cases = [
    [-0.8, -1],
    [-0.35, -0.5],
    [0.1, 0],
    [0.35, 0.5],
    [0.6, 1],
    [-1, -1],
    [0.9, 1],
  ] as const;
  for (const [raw, wanted] of cases) {
    near(calibrated(raw, range), wanted);
  }
  assert.equal(calibrated(0.5, { low: 0, center: 0, high: 0 }), 0, 'no travel is no stick');
});

void test('a deadband releases the middle, and the stick still reaches both ends', () => {
  const feel = { deadband: 0.1, expo: 0 };
  assert.equal(Math.abs(shaped(0.1, feel)), 0);
  assert.equal(Math.abs(shaped(-0.05, feel)), 0);
  near(shaped(0.55, feel), 0.5);
  near(shaped(-0.55, feel), -0.5);
  near(shaped(1, feel), 1);
  near(shaped(-1, feel), -1);
});

void test('expo is gentler in the middle, the same at the ends, and never turns back', () => {
  near(shaped(0.5, { deadband: 0, expo: 0.4 }), 0.6 * 0.5 + 0.4 * 0.125);
  near(shaped(-0.5, { deadband: 0, expo: 1 }), -0.125);
  near(shaped(1, { deadband: 0, expo: 0.7 }), 1);
  const steps = Array.from({ length: 201 }, (_, index) => index / 100 - 1);
  const values = steps.map((value) => shaped(value, { deadband: 0.08, expo: 1 }));
  assert.deepEqual(
    values,
    values.toSorted((a, b) => a - b),
  );
});

void test("a gamepad's sticks go the pilot's way: right, back and up", () => {
  const settings = usualSettings(pad('standard', []));
  // Left stick up and to the left, right stick to the right and back.
  const sticks = readSticks(settings, stateOf(pad('standard', [-1, -1, 1, 1])));
  assert.deepEqual(sticks, { roll: 1, pitch: 1, yaw: -1, throttle: 1 });
  const rest = readSticks(settings, stateOf(pad('standard', [0.05, -0.03, 0.01, 0])));
  assert.deepEqual(rest, RELEASED, 'a little play is released, and no stick is −0');
});

void test("a radio's channels are aileron, elevator, throttle and rudder", () => {
  const settings = usualSettings(pad('', []));
  // Elevator forward puts the nose down.
  const sticks = readSticks(settings, stateOf(pad('', [1, 1, -1, 1, 0, 0, 0, 0])));
  assert.deepEqual(sticks, { roll: 1, pitch: -1, yaw: 1, throttle: -1 });
  assert.deepEqual(readSticks(settings, { axes: [], buttons: [] }), RELEASED);
});

void test('a button goes to the next mode once for each press, and not for one held already', () => {
  const settings: PilotSettings = {
    ...KEYBOARD_SETTINGS,
    modeInput: { kind: 'button', index: 1 },
  };
  const read = (state: ModeState, down: boolean): ModeState =>
    readMode(state, settings, { axes: [], buttons: [false, down] });
  let state = read(TAKING_OVER, true);
  assert.equal(state.mode, 'position');
  for (const mode of ['altitude', 'angle', 'acro', 'position']) {
    state = read(read(read(state, false), true), true);
    assert.equal(state.mode, mode);
  }
  assert.deepEqual(MODES.map(nextMode), ['altitude', 'angle', 'acro', 'position']);
});

void test('a switch chooses its own mode when it moves, and leaves the key M its say', () => {
  const settings: PilotSettings = {
    ...KEYBOARD_SETTINGS,
    modeInput: { kind: 'switch', index: 4, modes: ['acro', 'angle', 'altitude'] },
  };
  const read = (state: ModeState, at: number): ModeState =>
    readMode(state, settings, { axes: [0, 0, 0, 0, at], buttons: [] });
  let state = read(TAKING_OVER, -1);
  assert.equal(state.mode, 'acro');
  state = read(state, 0);
  assert.equal(state.mode, 'angle');
  state = read({ ...state, mode: 'position' }, 0.2);
  assert.equal(state.mode, 'position', 'the switch has not moved');
  assert.equal(read(state, 1).mode, 'altitude');
});

void test('full stick in acro is the rate that is set, in radians', () => {
  const settings = { ...KEYBOARD_SETTINGS, ratesDegS: { roll: 360, pitch: 180, yaw: 90 } };
  const command = commandFor('acro', { roll: 1, pitch: -1, yaw: 0.5, throttle: 0.25 }, settings);
  near(command.roll, 2 * Math.PI);
  near(command.pitch, -Math.PI);
  near(command.yaw, Math.PI / 4);
  assert.equal(command.throttle, 0.25);
  const sticks = { ...RELEASED, roll: 1 };
  assert.deepEqual(commandFor('angle', sticks, settings), { mode: 'angle', ...sticks });
});

void test('commands are the same only if every part is', () => {
  const command = { mode: 'angle', ...RELEASED } as const;
  assert.ok(sameCommand(command, { ...command }));
  assert.ok(!sameCommand(command, { ...command, mode: 'acro' }));
  for (const name of ['roll', 'pitch', 'yaw', 'throttle']) {
    assert.ok(!sameCommand(command, { ...command, [name]: 0.1 }), name);
  }
});

void test('a held key moves its stick out, and it comes back twice as fast', () => {
  const keys = new KeyboardSticks();
  const held = new Set(['KeyW', 'ArrowUp', 'KeyA', 'ArrowRight', 'KeyE']);
  const { axes } = keys.step(held, 0.1);
  [0.3, -0.3, -0.3, 0.3].forEach((wanted, index) => {
    near(axes[index] ?? 0, wanted);
  });
  // A second later the page draws again: the sticks don't leap to their ends.
  near(keys.step(held, 1).axes[0] ?? 0, 0.6);
  assert.deepEqual(keys.step(new Set(), 0.1).axes, [0, 0, 0, 0]);
  keys.step(new Set(['ArrowLeft', 'ArrowRight']), 0.1);
  assert.equal(keys.step(new Set(['ArrowLeft', 'ArrowRight']), 0.1).axes[0], 0, 'both are neither');
  for (let index = 0; index < 10; index += 1) {
    keys.step(new Set(['ArrowDown']), 0.1);
  }
  assert.equal(keys.step(new Set(['ArrowDown']), 0.1).axes[1], 1);
});

void test('calibration learns the travel of the axes in use, and refuses sticks left alone', () => {
  const settings = usualSettings(pad('', []));
  const calibration = new Calibration([0.1, 0, -0.05, 0, 0]);
  calibration.watch([-0.7, -0.9, -0.95, -1, 0]);
  assert.throws(() => calibration.finish(settings), /both ends: roll, pitch, yaw, throttle/);
  calibration.watch([0.8, 0.9, 0.9, 0.1, 0]);
  assert.throws(() => calibration.finish(settings), /both ends: yaw\./);
  calibration.watch([0, 0, 0, 1, 0]);
  const { roll, throttle } = calibration.finish(settings).sticks;
  assert.deepEqual([roll.low, roll.center, roll.high], [-0.7, 0.1, 0.8]);
  assert.deepEqual([throttle.low, throttle.center, throttle.high], [-0.95, -0.05, 0.9]);
  assert.equal(roll.deadband, 0.02, 'the rest stays');
  const sixth = withStick(settings, 'yaw', { axis: 5 });
  assert.throws(() => calibration.finish(sixth), /both ends: yaw\./, 'an axis that is not there');
});

function shelf(): Shelf & { readonly kept: Map<string, string> } {
  const kept = new Map<string, string>();
  return {
    kept,
    getItem: (key) => kept.get(key) ?? null,
    setItem: (key, text): void => {
      kept.set(key, text);
    },
  };
}

void test('settings are kept for each device by itself', () => {
  const [usual, store] = [KEYBOARD_SETTINGS, shelf()];
  const changed: PilotSettings = {
    ...withStick(usual, 'pitch', { reversed: true, expo: 0.5 }),
    modeInput: { kind: 'switch', index: 4, modes: ['angle', 'altitude', 'acro'] },
  };
  assert.ok(saveSettings(store, 'one', changed));
  assert.deepEqual(loadSettings(store, 'one', usual), changed);
  assert.equal(loadSettings(store, 'other', usual), usual);
  const button: PilotSettings = { ...usual, modeInput: { kind: 'button', index: 7 } };
  assert.deepEqual(parseSettings(JSON.stringify(button)), button);
});

void test('kept settings that make no sense give way to the usual ones', () => {
  const usual = KEYBOARD_SETTINGS;
  const broken: readonly unknown[] = [
    null,
    {},
    { ...usual, sticks: { ...usual.sticks, yaw: undefined } },
    withStick(usual, 'roll', { deadband: 1 }),
    withStick(usual, 'roll', { expo: -0.1 }),
    withStick(usual, 'roll', { axis: 0.5 }),
    withStick(usual, 'roll', { low: 0.5 }),
    { ...usual, ratesDegS: { ...usual.ratesDegS, yaw: 9000 } },
    { ...usual, modeInput: { kind: 'switch', index: 1, modes: ['angle', 'manual', 'acro'] } },
  ];
  for (const settings of broken) {
    const store = shelf();
    store.kept.set('mjk-viewer.pilot.pad', JSON.stringify(settings));
    assert.equal(loadSettings(store, 'pad', usual), usual, JSON.stringify(settings));
  }
  const store = shelf();
  store.kept.set('mjk-viewer.pilot.pad', '{');
  assert.equal(loadSettings(store, 'pad', usual), usual);
});

void test('a browser that keeps nothing still has settings', () => {
  const refuse = (): never => {
    throw new Error('blocked');
  };
  const blocked: Shelf = { getItem: refuse, setItem: refuse };
  assert.equal(loadSettings(blocked, 'pad', KEYBOARD_SETTINGS), KEYBOARD_SETTINGS);
  assert.equal(saveSettings(blocked, 'pad', KEYBOARD_SETTINGS), false);
});

void test("a device's name is shown without what browsers add", () => {
  const named = (id: string): string => nameOf({ ...pad('', []), id });
  const chrome = 'EdgeTX Radiomaster TX16S Joystick (Vendor: 1209 Product: 4f54)';
  assert.equal(named(chrome), 'EdgeTX Radiomaster TX16S Joystick');
  assert.equal(named('1209-4f54-EdgeTX Joystick'), 'EdgeTX Joystick');
  assert.equal(named(' '), 'Game controller');
});
