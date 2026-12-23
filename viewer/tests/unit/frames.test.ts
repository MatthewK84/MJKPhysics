/** The one conversion from the engine's axes to the screen's (#34; CONV-4 and CONV-5). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { toRenderAttitude, toRenderPosition } from '../../src/frames.ts';
import type { NedQuaternion, NedVector } from '../../src/frames.ts';

type Triple = readonly [number, number, number];

function cross(a: Triple, b: Triple): Triple {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** `v` turned by the unit quaternion with scalar `w` and vector `u`: v + 2w(u×v) + 2u×(u×v). */
function turned(w: number, u: Triple, v: Triple): Triple {
  const once = cross(u, v);
  const twice = cross(u, once);
  return [
    v[0] + 2 * (w * once[0] + twice[0]),
    v[1] + 2 * (w * once[1] + twice[1]),
    v[2] + 2 * (w * once[2] + twice[2]),
  ];
}

function assertClose(actual: readonly number[], expected: readonly number[], what: string): void {
  assert.equal(actual.length, expected.length);
  actual.forEach((value, index) => {
    const wanted = expected[index] ?? Number.NaN;
    assert.ok(
      Math.abs(value - wanted) < 1e-12,
      `${what}: ${String(actual)} is not ${String(expected)}`,
    );
  });
}

void test('north goes into the screen, east goes right and down goes down', () => {
  assert.deepEqual(toRenderPosition([1, 0, 0]), [0, 0, -1]);
  assert.deepEqual(toRenderPosition([0, 1, 0]), [1, 0, 0]);
  assert.deepEqual(toRenderPosition([0, 0, 1]), [0, -1, 0]);
  assert.deepEqual(toRenderPosition([1.5, -2.5, -3.5]), [-2.5, 3.5, -1.5]);
});

void test('the screen axes are right-handed, so nothing is mirrored', () => {
  const [north, east, down] = [
    toRenderPosition([1, 0, 0]),
    toRenderPosition([0, 1, 0]),
    toRenderPosition([0, 0, 1]),
  ];
  assertClose(cross(north, east), down, 'north × east');
});

void test('a level vehicle facing north is unturned, with the scalar last', () => {
  assert.deepEqual(toRenderAttitude([1, 0, 0, 0]), [0, 0, 0, 1]);
});

void test('roll, pitch and yaw look right on the screen', () => {
  const [half, forward, right]: [number, NedVector, NedVector] = [
    Math.SQRT1_2,
    [1, 0, 0],
    [0, 1, 0],
  ];
  const onScreen = (attitude: NedQuaternion, body: NedVector): Triple => {
    const [x, y, z, w] = toRenderAttitude(attitude);
    return turned(w, [x, y, z], toRenderPosition(body));
  };
  assertClose(onScreen([half, half, 0, 0], right), [0, -1, 0], 'roll right: right side down');
  assertClose(onScreen([half, 0, half, 0], forward), [0, 1, 0], 'pitch up: nose up');
  assertClose(onScreen([half, 0, 0, half], forward), [1, 0, 0], 'yaw right: nose east');
});

void test('turning then converting is converting then turning, for any attitude', () => {
  const vectors: readonly NedVector[] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
    [0.3, -1.7, 2.9],
  ];
  for (let index = 0; index < 200; index += 1) {
    // Attitudes spread over every direction, without random numbers.
    const raw = [
      Math.sin(index),
      Math.cos(3 * index),
      Math.sin(5 * index + 1),
      Math.cos(7 * index),
    ];
    const length = Math.hypot(...raw);
    const [w = 0, x = 0, y = 0, z = 0] = raw.map((value) => value / length);
    const [sx, sy, sz, sw] = toRenderAttitude([w, x, y, z]);
    for (const vector of vectors) {
      assertClose(
        turned(sw, [sx, sy, sz], toRenderPosition(vector)),
        toRenderPosition(turned(w, [x, y, z], vector)),
        `attitude ${String(index)}`,
      );
    }
  }
});
