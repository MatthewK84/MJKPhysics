/** Blending between two states, and choosing what to draw at a moment (#34). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import type { Loads } from '../../src/loading/loads.ts';
import { NO_AIR, poseAt, poseLayout, readPose } from '../../src/interpolate.ts';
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
  'surface_angle_0',
  'surface_angle_1',
  ...['x', 'y', 'z'].map((axis) => `mass_center_${axis}`),
  ...['rope_top_', 'rope_end_', 'load_'].flatMap((name) =>
    ['north', 'east', 'down'].map((axis) => name + axis),
  ),
  ...['w', 'x', 'y', 'z'].map((axis) => `load_attitude_${axis}`),
  ...['0', '1'].flatMap((part) => [
    ...['north', 'east', 'down'].map((axis) => `part_${axis}_${part}`),
    ...['w', 'x', 'y', 'z'].map((axis) => `part_attitude_${axis}_${part}`),
  ]),
  'velocity_east',
  'velocity_down',
  ...['north', 'east', 'down'].map((axis) => `wind_${axis}`),
  'gust_crossed_0',
  'rotor_thrust_0',
  'rotor_thrust_1',
];
/** The vehicle's velocity to the east and down, the wind, and the rotors' air. */
const AIR = [98, 97, 1, 8, 0, 12, 5, 6];
/** A whole vehicle without a load. */
const NOTHING_LOOSE = [0, 0, 0, ...Array.from({ length: 27 }, () => Number.NaN)];

/** A pose at `timeS`, `timeS` meters north and yawed by `degrees`. */
function pose(timeS: number, degrees: number): Pose {
  const half = (degrees * Math.PI) / 360;
  return {
    timeS,
    position: [timeS, 0, -1],
    attitude: [Math.cos(half), 0, 0, Math.sin(half)],
    rotors: [{ angleRad: 100 * timeS, speedRadS: 100 + timeS }],
    surfaces: [0.1 * timeS, -0.2 * timeS],
    loose: { parts: [] },
    air: NO_AIR,
  };
}

/** The yaw of a pose that only yaws, in degrees. */
function yawOf({ attitude: [w, , , z] }: Pose): number {
  return (Math.atan2(z, w) * 360) / Math.PI;
}

void test("a pose is read from the state by its fields' names", () => {
  const state = Float64Array.of(
    0.25,
    1,
    2,
    -3,
    99,
    0.5,
    -0.5,
    0.5,
    -0.5,
    400,
    500,
    7,
    8,
    0.1,
    -0.2,
    ...NOTHING_LOOSE,
    ...AIR,
  );
  assert.deepEqual(readPose(state, poseLayout(FIELDS)), {
    timeS: 0.25,
    position: [1, 2, -3],
    attitude: [0.5, -0.5, 0.5, -0.5],
    rotors: [
      { angleRad: 7, speedRadS: 400, isBare: false },
      { angleRad: 8, speedRadS: 500, isBare: false },
    ],
    surfaces: [0.1, -0.2],
    loose: { parts: [undefined, undefined] },
    air: { windMS: [1, 8, 0], velocityMS: [99, 98, 97], crossedM: [12], thrustsN: [5, 6] },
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
  assert.deepEqual(middle.rotors, [{ angleRad: 200, speedRadS: 102, isBare: false }]);
  const [one = Number.NaN, other = Number.NaN] = middle.surfaces;
  assert.ok(Math.abs(one - 0.2) < 1e-15 && Math.abs(other + 0.4) < 1e-15);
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

/** A row whose vehicle is `ms` milliseconds into the flight, and as many meters north. */
function rowAt(ms: number): Float64Array<ArrayBuffer> {
  const state = [ms / 1000, ms, 0, -1, 0, 1, 0, 0, 0, 400, 400, ms, ms, 0, 0];
  return Float64Array.of(...state, ...NOTHING_LOOSE, ...AIR);
}

function rowsAt(...times: readonly number[]): Float64Array<ArrayBuffer> {
  return Float64Array.from(times.flatMap((ms) => [...rowAt(ms)]));
}

/** A playback that has just taken rows at `times`, at 5000 on the clock, at `speed`. */
function played(speed: number, ...times: readonly number[]): Playback {
  const playback = new Playback({ fields: FIELDS, lengthMs: 1000 });
  const flightMs = times.at(-1) ?? 0;
  const clock = { atMs: 5000, flightMs, speed };
  playback.receive({ rows: rowsAt(...times), clock, flownMs: flightMs });
  return playback;
}

void test('the flight is drawn one update late, between two rows', () => {
  const playback = played(1, 0, 8, 16);
  assert.equal(playback.timeAt(5004), 12);
  assert.ok(Math.abs((playback.poseAt(12)?.position[0] ?? 0) - 12) < 1e-9);
  // A late worker holds the vehicle at the latest state.
  assert.equal(playback.timeAt(5800), 16);
  assert.equal(playback.poseAt(16)?.position[0], 16);
  // Before the first row of a flight there is nothing to go back to.
  assert.equal(played(1, 0).timeAt(5000), 0);
});

void test('the delay is one update at any speed, and a tick more in slow motion', () => {
  assert.equal(played(4, 0, 8, 16, 24, 32).timeAt(5002), 32 + 8 - 32);
  assert.ok(Math.abs(played(0.5, 0, 8, 16).timeAt(5002) - (16 + 1 - 5)) < 1e-9);
});

void test('a flight that stands still is drawn exactly where it is', () => {
  const playback = played(0, 0, 8, 13);
  assert.equal(playback.running, false);
  assert.equal(playback.timeAt(9999), 13);
  assert.equal(playback.poseAt(13)?.position[0], 13);
});

void test('while a moment is sought it is shown, until the flight is there', () => {
  const playback = played(1, 0, 8, 16, 24);
  assert.equal(playback.seek(12), 12);
  assert.equal(playback.timeAt(5000), 12);
  assert.equal(playback.seek(900), 24, 'not beyond what was flown');
  assert.equal(playback.seek(9.6), 10);
  // The answer to an earlier pause changes nothing.
  playback.receive({
    rows: rowAt(24),
    clock: { atMs: 5001, flightMs: 24, speed: 0 },
    flownMs: 24,
  });
  assert.equal(playback.timeAt(5002), 10);
  playback.receive({
    rows: rowAt(10),
    clock: { atMs: 5002, flightMs: 10, speed: 0 },
    flownMs: 24,
  });
  playback.receive({
    rows: rowAt(16),
    clock: { atMs: 5002, flightMs: 10, speed: 1 },
    flownMs: 24,
  });
  assert.equal(playback.timeAt(5012), 12);
  assert.equal(playback.flownMs, 24);
});

void test('when less has been flown than before, the rest is forgotten', () => {
  const playback = played(0, 0, 8, 16, 24, 32);
  playback.receive({
    rows: rowAt(16),
    clock: { atMs: 5002, flightMs: 16, speed: 0 },
    flownMs: 16,
  });
  assert.equal(playback.flownMs, 16);
  assert.equal(playback.history.after(17), undefined);
  assert.equal(playback.poseAt(30)?.position[0], 16);
});

void test('the loads shown are those nearest the moment, and none from far away', () => {
  const playback = new Playback({ fields: FIELDS, lengthMs: 1000 });
  const clock = { atMs: 0, flightMs: 0, speed: 0 };
  const hear = (timeMs: number): void => {
    const loads: Loads = { rotors: [], wing: { widthM: timeMs, strips: [] } };
    playback.receive({
      rows: new Float64Array(0),
      clock,
      flownMs: timeMs,
      loads: { timeMs, loads },
    });
  };
  assert.equal(playback.loadsAt(0), undefined);
  for (const timeMs of [100, 116, 132]) {
    hear(timeMs);
  }
  const widthAt = (timeMs: number): number | undefined => playback.loadsAt(timeMs)?.wing?.widthM;
  assert.deepEqual([90, 107, 109, 131, 232, 233].map(widthAt), [
    100,
    100,
    116,
    132,
    132,
    undefined,
  ]);
  // Going back and taking over there forgets what will not happen.
  hear(116);
  assert.equal(widthAt(140), 116);
  assert.equal(playback.loadsHeard, 4);
});
