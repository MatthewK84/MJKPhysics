/** Blending between two states, and choosing what to draw at a moment (#34). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { poseAt, poseLayout, readPose } from '../../src/interpolate.ts';
import type { Pose } from '../../src/interpolate.ts';
import { UPDATE_MS } from '../../src/physics/pacer.ts';
import { Playback } from '../../src/playback.ts';

const FIELDS = [
  'time',
  'north',
  'east',
  'down',
  'velocity_north',
  'attitude_w',
  'attitude_x',
  'attitude_y',
  'attitude_z',
  'rotor_speed_0',
  'rotor_speed_1',
  'rotor_angle_0',
  'rotor_angle_1',
];

/** A pose at `timeS`, `timeS` meters north and yawed by `degrees`. */
function pose(timeS: number, degrees: number): Pose {
  const half = (degrees * Math.PI) / 360;
  return {
    timeS,
    position: [timeS, 0, -1],
    attitude: [Math.cos(half), 0, 0, Math.sin(half)],
    rotors: [{ angleRad: 100 * timeS, speedRadS: 100 + timeS }],
  };
}

/** The yaw of a pose that only yaws, in degrees. */
function yawOf({ attitude: [w, , , z] }: Pose): number {
  return (Math.atan2(z, w) * 360) / Math.PI;
}

void test("a pose is read from the state by its fields' names", () => {
  const state = Float64Array.of(0.25, 1, 2, -3, 99, 0.5, -0.5, 0.5, -0.5, 400, 500, 7, 8);
  assert.deepEqual(readPose(state, poseLayout(FIELDS)), {
    timeS: 0.25,
    position: [1, 2, -3],
    attitude: [0.5, -0.5, 0.5, -0.5],
    rotors: [
      { angleRad: 7, speedRadS: 400 },
      { angleRad: 8, speedRadS: 500 },
    ],
  });
  assert.throws(() => poseLayout(['time', 'north']), /no field called east/);
  assert.throws(() => readPose(new Float64Array(3), poseLayout(FIELDS)), RangeError);
});

void test('halfway in time is halfway in place and turn', () => {
  const middle = poseAt(pose(1, 10), pose(3, 30), 2);
  assert.equal(middle.timeS, 2);
  assert.equal(middle.position[0], 2);
  assert.ok(Math.abs(yawOf(middle) - 20) < 1e-9);
  // 100 rad in between are 16 turns, and none is lost.
  assert.deepEqual(middle.rotors, [{ angleRad: 200, speedRadS: 102 }]);
  assert.ok(Math.abs(Math.hypot(...middle.attitude) - 1) < 1e-15);
});

void test('a turn takes the short way around, whichever sign the quaternion has', () => {
  const to = pose(1, 350);
  const [w, x, y, z] = to.attitude;
  const other: Pose = { ...to, attitude: [-w, -x, -y, -z] };
  const [cosine] = poseAt(pose(0, 10), to, 0.5).attitude;
  assert.ok(Math.abs(Math.abs(cosine) - 1) < 1e-12, 'halfway from 10 to 350 degrees is 0, not 180');
  const same = poseAt(pose(0, 10), other, 0.5).attitude;
  assert.ok(Math.abs(Math.abs(same[0]) - 1) < 1e-12);
});

void test('blending two states of a fast turn stays within 0.001 degrees of a steady one', () => {
  const perUpdate = (1000 * UPDATE_MS) / 1000;
  for (let share = 0; share <= 1; share += 1 / 64) {
    const yaw = yawOf(poseAt(pose(0, 0), pose(1, perUpdate), share));
    assert.ok(Math.abs(yaw - share * perUpdate) < 0.001, `${String(share)}: ${String(yaw)}`);
  }
});

void test('outside the two states, the nearer one is drawn unchanged', () => {
  const [from, to] = [pose(1, 0), pose(2, 5)];
  assert.equal(poseAt(from, to, 0.5), from);
  assert.equal(poseAt(from, to, 1), from);
  assert.equal(poseAt(from, to, 2), to);
  assert.equal(poseAt(from, to, 9), to);
  assert.equal(poseAt(from, from, 1), from);
});

void test('the flight is drawn one update late, between the two latest states', () => {
  const playback = new Playback();
  assert.equal(playback.at(0), undefined);
  const started = 5000;
  const update = UPDATE_MS / 1000;
  playback.receive(pose(0, 0), started);
  assert.equal(playback.at(started)?.timeS, 0);
  playback.receive(pose(update, 0), started);
  playback.receive(pose(2 * update, 0), started);
  // Halfway to the next state, the one before the latest is half an update behind what is drawn.
  const drawn = playback.at(started + 2.5 * UPDATE_MS);
  assert.ok(Math.abs((drawn?.timeS ?? 0) - 1.5 * update) < 1e-12);
  // A late worker holds the vehicle at the latest state.
  assert.equal(playback.at(started + 100 * UPDATE_MS)?.timeS, 2 * update);
});
