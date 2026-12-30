/** Saved flights and camera paths (#70), without an engine or a page. */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Quaternion, Vector3 } from 'three/webgpu';

import type { Subject, View } from '../../src/cameras/view.ts';
import { lookingAt } from '../../src/cameras/view.ts';
import { terrainCalled } from '../../src/physics/scenario-files.ts';
import { NO_PATH, keyOf, viewsOf, withKey, withoutKey } from '../../src/replay/camera-path.ts';
import type { Anchor, CameraPath } from '../../src/replay/camera-path.ts';
import { keepPath, keptPath } from '../../src/replay/kept.ts';
import { pathText, readPath } from '../../src/replay/path-file.ts';
import { readRunLog, shortened } from '../../src/replay/run-log.ts';

const LARGEST = '18446744073709551615';

/** A run log, with `changes` to its fields. */
function logText(changes: Readonly<Record<string, unknown>> = {}): string {
  const log = {
    format_version: 3,
    scenario: 'hover',
    seed: 0,
    physics_hz: 1000,
    ticks: 5000,
    source: {
      scenario_file: 'scenario',
      scenario_text: 'name = "hover" # "seed": 3,',
      airframe_file: 'airframe',
      airframe_text: 'name = "x"',
      terrain: { file: '../terrain/foothills.terrain', hash: '00' },
    },
    inputs: [
      { tick: 20, command: { angle: { roll: 0.1, pitch: -0.2, yaw: 0, throttle: 0.5 } } },
      { tick: 40, command: { acro: { rates_rad_s: [1, 2, 3], throttle: -1 } } },
      { tick: 41, command: { autopilot: { motors: [0, 0.25, 0.5, 1] } } },
      { tick: 42, command: { autopilot: { motors: [0.5, 0, 0, 0], surfaces: [-1, 0.5] } } },
    ],
    final_hash: 'cafe',
    channels: [{ name: 'x', values: [1, 2, 3] }],
    ...changes,
  };
  return JSON.stringify(log).replace('"seed":0', `"seed":${LARGEST}`);
}

void test('a run log is read with every digit of its seed, and so is what is kept of it', () => {
  const text = logText();
  const flight = readRunLog(text);
  assert.equal(flight.seed, 2n ** 64n - 1n);
  assert.equal(flight.ticks, 5000);
  assert.equal(flight.terrainFile, '../terrain/foothills.terrain');
  assert.deepEqual(flight.commands, [
    { tick: 20, command: { mode: 'angle', roll: 0.1, pitch: -0.2, yaw: 0, throttle: 0.5 } },
    { tick: 40, command: { mode: 'acro', roll: 1, pitch: 2, yaw: 3, throttle: -1 } },
    { tick: 41, command: { mode: 'autopilot', motors: [0, 0.25, 0.5, 1], surfaces: [] } },
    { tick: 42, command: { mode: 'autopilot', motors: [0.5, 0, 0, 0], surfaces: [-1, 0.5] } },
  ]);
  const kept = shortened(text);
  assert.deepEqual(readRunLog(kept), flight);
  assert.ok(!kept.includes('channels'));
});

void test('what is no run log is refused, and why', () => {
  const [first] = [{ tick: 20, command: { warp: {} } }];
  for (const [text, why] of [
    ['hello', /not JSON/],
    ['[]', /no fields/],
    [logText({ format_version: 2 }), /format_version is not 3/],
    [logText({ source: undefined }), /reference scenario/],
    [logText({ ticks: 1.5 }), /length is not a whole number/],
    [logText({ inputs: {} }), /no inputs/],
    [logText({ inputs: [first] }), /does not fly "warp"/],
    [logText({ inputs: [{ tick: 1, command: { angle: { roll: 'x' } } }] }), /roll is not a number/],
    [logText({ inputs: [{ tick: 1, command: { autopilot: {} } }] }), /no motors/],
    [
      logText({ inputs: [{ tick: 1, command: { autopilot: { motors: ['x'] } } }] }),
      /motor is not a number/,
    ],
    [logText({ final_hash: 7 }), /final_hash is not a text/],
    [logText().replace(LARGEST, '-1'), /no seed/],
  ] as const) {
    assert.throws(() => readRunLog(text), why);
  }
});

void test('a terrain file is found by its name', () => {
  const files = { '/terrain/foothills.terrain': 'there', '/terrain/plain.terrain': 'other' };
  assert.equal(terrainCalled(files, '../../terrain/foothills.terrain'), 'there');
  assert.throws(() => terrainCalled(files, 'hills.terrain'), /hills\.terrain, is not built into/);
});

/** A vehicle that flies a curve. */
function subjectAt(timeS: number): Subject {
  return {
    place: new Vector3(4 * timeS, 10 + timeS, -timeS * timeS),
    timeS,
    attitude: new Quaternion(),
    spanM: 1,
    mount: new Vector3(),
    groundM: () => 0,
  };
}

/** A path with a key for each of the views `seen` at these times. */
function pathOf(anchor: Anchor, seen: readonly (readonly [number, View])[]): CameraPath {
  return seen.reduce<CameraPath>(
    (path, [timeS, view]) => withKey(path, keyOf(timeS, view, subjectAt(timeS))),
    { ...NO_PATH, anchor },
  );
}

/** From `position` toward the vehicle at `timeS`. */
function watching(timeS: number, position: Vector3, fovDeg = 45): View {
  const attitude = lookingAt(position, subjectAt(timeS).place);
  return { position, attitude, fovDeg, bend: 0 };
}

const SEEN = [
  [1, watching(1, new Vector3(0, 2, 5))],
  [3, watching(3, new Vector3(5, 8, 4), 20)],
  [4, watching(4, new Vector3(20, 9, -30), 60)],
  [9, watching(9, new Vector3(40, 3, -60))],
] as const;

void test('a path goes through its keys, with the vehicle in the middle all the way', () => {
  for (const anchor of ['ground', 'vehicle'] as const) {
    const read = viewsOf(pathOf(anchor, SEEN));
    for (const [timeS, view] of SEEN) {
      const found = read(subjectAt(timeS));
      assert.ok(found !== undefined);
      assert.ok(found.position.distanceTo(view.position) < 1e-9);
      assert.ok(found.attitude.angleTo(view.attitude) < 1e-6);
      assert.ok(Math.abs(found.fovDeg - view.fovDeg) < 1e-9);
    }
    for (let timeS = 1; timeS < 9; timeS += 0.1) {
      const { place } = subjectAt(timeS);
      const found = read(subjectAt(timeS));
      assert.ok(found !== undefined);
      const { position, attitude } = found;
      const ahead = new Vector3(0, 0, -1).applyQuaternion(attitude);
      assert.ok(ahead.angleTo(place.sub(position)) < 1e-6);
    }
  }
});

void test('a path does not jerk, and stands before its first key and after its last', () => {
  const read = viewsOf(pathOf('ground', SEEN));
  const at = (timeS: number): Vector3 => read(subjectAt(timeS))?.position ?? new Vector3();
  const speed = (timeS: number, step: number): Vector3 =>
    at(timeS + step)
      .sub(at(timeS))
      .divideScalar(step);
  for (const timeS of [1, 3, 4, 9]) {
    assert.ok(speed(timeS, 1e-5).distanceTo(speed(timeS, -1e-5)) < 1e-2, String(timeS));
  }
  assert.ok(at(0).distanceTo(new Vector3(0, 2, 5)) < 1e-9);
  assert.ok(at(99).distanceTo(new Vector3(40, 3, -60)) < 1e-9);
});

void test('a path that goes along keeps its distance', () => {
  const [offset, times] = [new Vector3(1, 2, 3), [0, 5]];
  const seen = times.map(
    (timeS) => [timeS, watching(timeS, subjectAt(timeS).place.add(offset))] as const,
  );
  const read = viewsOf(pathOf('vehicle', seen));
  const subject = subjectAt(3.3);
  const view = read(subject);
  assert.ok(view !== undefined && view.position.sub(subject.place).distanceTo(offset) < 1e-9);
});

void test('an attitude and its opposite sign are the same turn, and a path takes the short way', () => {
  const [first, second] = [watching(1, new Vector3(0, 2, 5)), watching(3, new Vector3(5, 8, 4))];
  const { x, y, z, w } = second.attitude;
  const flipped = { ...second, attitude: new Quaternion(-x, -y, -z, -w) };
  const [usual, other] = [second, flipped].map((view) =>
    viewsOf(
      pathOf('ground', [
        [1, first],
        [3, view],
      ]),
    )(subjectAt(2)),
  );
  assert.ok(usual !== undefined && other !== undefined);
  assert.ok(usual.attitude.angleTo(other.attitude) < 1e-9);
});

void test('a key takes the place of one at almost the same time, and keys can go', () => {
  const [, second] = SEEN;
  const path = pathOf('ground', SEEN);
  const moved = withKey(path, keyOf(3.02, second[1], subjectAt(3.02)));
  assert.deepEqual(
    moved.keys.map(({ timeS }) => timeS),
    [1, 3.02, 4, 9],
  );
  assert.deepEqual(
    withoutKey(moved, 3.02).keys.map(({ timeS }) => timeS),
    [1, 4, 9],
  );
  assert.equal(viewsOf(NO_PATH)(subjectAt(1)), undefined);
});

void test('a path is the same after it was saved and opened, and others are refused', () => {
  const path = pathOf('vehicle', SEEN);
  const text = pathText(path);
  assert.deepEqual(readPath(text), path);
  for (const [wrong, why] of [
    ['?', /not JSON/],
    ['3', /the file is no object/],
    [text.replace('"format_version": 1', '"format_version": 9'), /format_version is not 1/],
    [text.replace('"vehicle"', '"moon"'), /no anchor or keys/],
    [text.replace('"fov_deg": 45', '"fov_deg": 200'), /fov_deg has to be from 1 to 170/],
    [text.replace('"time_s": 1', '"time_s": -1'), /time_s has to be from 0/],
    [text.replace('"attitude": [', '"attitude": [ 2,'), /attitude has to be 4 numbers/],
    [text.replace('"bend": 0', '"bend": "no"'), /bend has to be 1 numbers/],
  ] as const) {
    assert.throws(() => readPath(wrong), why);
  }
});

void test('a browser that keeps nothing for pages has no kept path, and the page starts', () => {
  // Node.js has no storage for a tab either, or an empty one.
  assert.equal(keptPath('hover'), undefined);
  assert.equal(typeof keepPath('square', ''), 'boolean');
  assert.equal(keptPath('hover'), undefined);
});
