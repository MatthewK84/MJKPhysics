/** What moves on its own beside the vehicle: read from the engine's numbers, and blended (#83). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { poseAt, poseLayout, readPose } from '../../src/interpolate.ts';
import type { Pose } from '../../src/interpolate.ts';

const PLACE = ['north', 'east', 'down'];
const TURN = ['attitude_w', 'attitude_x', 'attitude_y', 'attitude_z'];
const FIELDS = [
  'time',
  ...PLACE,
  ...TURN,
  ...PLACE.flatMap((axis) => [`wind_${axis}`, `velocity_${axis}`]),
  'rotor_speed_0',
  'rotor_angle_0',
  'mass_center_x',
  'mass_center_y',
  'mass_center_z',
  ...['rope_top_', 'rope_end_'].flatMap((name) => PLACE.map((axis) => name + axis)),
  ...[...PLACE, ...TURN].map((name) => `load_${name}`),
  ...['0', '1'].flatMap((part) => [...PLACE, ...TURN].map((name) => `part_${name}_${part}`)),
];
const LAYOUT = poseLayout(FIELDS);

/** The pose in a state of zeros with these numbers in it; every loose thing not named is absent. */
function poseOf(numbers: Readonly<Record<string, number>>): Pose {
  const isLoose = (name: string): boolean => /^(?:rope|load|part)_/.test(name);
  const usual = (name: string): number => (isLoose(name) ? Number.NaN : 0);
  const state = FIELDS.map((name) => numbers[name] ?? (name === 'attitude_w' ? 1 : usual(name)));
  return readPose(Float64Array.from(state), LAYOUT);
}

/** Something called `name` that is `north` meters north and yawed half a turn. */
function thing(name: string, north: number, after = ''): Readonly<Record<string, number>> {
  const numbers = [north, 1, -2, 0, 0, 0, 1];
  return Object.fromEntries(
    [...PLACE, ...TURN].map((part, index) => [name + part + after, numbers[index] ?? 0]),
  );
}

function rope(north: number): Readonly<Record<string, number>> {
  const ends = [north, 0, -5, north, 0, -4];
  const names = ['rope_top_', 'rope_end_'].flatMap((name) => PLACE.map((axis) => name + axis));
  return Object.fromEntries(names.map((name, index) => [name, ends[index] ?? 0]));
}

void test('a load and a lost part are read, and what is not there is left out', () => {
  const { loose, rotors } = poseOf({
    ...rope(3),
    ...thing('load_', 3),
    ...thing('part_', 7, '_0'),
  });
  const attitude = [0, 0, 0, 1];
  assert.deepEqual(loose.rope, [
    [3, 0, -5],
    [3, 0, -4],
  ]);
  assert.deepEqual(loose.load, { position: [3, 1, -2], attitude });
  assert.deepEqual(loose.parts, [{ position: [7, 1, -2], attitude }, undefined]);
  assert.equal(rotors[0]?.isBare, true);
  assert.deepEqual(poseOf({}).loose, { parts: [undefined, undefined] });
  assert.equal(poseOf({}).rotors[0]?.isBare, false);
});

void test('a vehicle that has lost a part is drawn where its whole center of mass would be', () => {
  // It faces east, and its center of mass has moved 0.1 m back and 0.02 m down: that is west.
  const quarter = { attitude_w: Math.SQRT1_2, attitude_z: Math.SQRT1_2 };
  const { position } = poseOf({ north: 1, east: 2, down: -3, mass_center_x: -0.1, ...quarter });
  const expected = [1, 2.1, -3];
  position.forEach((value, axis) => {
    assert.ok(Math.abs(value - (expected[axis] ?? Number.NaN)) < 1e-12, position.join());
  });
});

void test('what is loose moves between two states, and comes off at the second', () => {
  const from = poseOf({ ...rope(0), ...thing('load_', 0), ...thing('part_', 0, '_0') });
  const to = poseOf({
    time: 1,
    ...rope(4),
    ...thing('load_', 4),
    ...thing('part_', 8, '_0'),
    ...thing('part_', 9, '_1'),
  });
  const { loose } = poseAt(from, to, 0.25);
  assert.deepEqual(loose.rope, [
    [1, 0, -5],
    [1, 0, -4],
  ]);
  assert.deepEqual(loose.load?.position, [1, 1, -2]);
  assert.deepEqual(loose.parts[0]?.position, [2, 1, -2]);
  assert.equal(loose.parts[1], undefined);
  assert.equal(poseAt(from, to, 1), to);
  assert.deepEqual(poseAt(poseOf({}), to, 0.5).loose, { parts: [undefined, undefined] });
});
