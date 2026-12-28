/** The patches of the ground (#62). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { PATCHES, patchPicture, patchPoints } from '../../src/ground/noise.ts';
import { mulberry32 } from '../../src/ground/random.ts';

const points = patchPoints();
const side = Math.sqrt(points.length);

function mean(values: Float64Array): number {
  return values.reduce((sum, value) => sum + value, 0) / values.length;
}

void test('the ground is no lighter or darker for its patches', () => {
  assert.equal(side % PATCHES, 0);
  assert.ok(Math.abs(mean(points)) < 1e-12);
  const stored = patchPicture().image.data;
  assert.ok(stored instanceof Uint8Array);
  const drawn = Float64Array.from(stored, (value) => (2 * value) / 255 - 1);
  assert.ok(Math.abs(mean(drawn)) < 0.001);
  // None is cut off at black or white.
  assert.ok(points.every((value) => Math.abs(value) < 1));
});

void test('the patches go on where their picture repeats', () => {
  const at = (row: number, column: number): number =>
    points[(row % side) * side + (column % side)] ?? Number.NaN;
  const lines = Array.from({ length: side }, (_, index) => index);
  const step = (from: number): number =>
    Math.max(
      ...lines.flatMap((own) => [
        Math.abs(at(own, from + 1) - at(own, from)),
        Math.abs(at(from + 1, own) - at(from, own)),
      ]),
    );
  const within = Math.max(...lines.slice(0, -1).map(step));
  assert.ok(step(side - 1) <= within);
  assert.ok(within < 0.35, String(within));
});

void test('the same seed gives the same numbers, from 0 to 1', () => {
  const [one, other] = [mulberry32(7), mulberry32(7)];
  const drawn = Array.from({ length: 1000 }, one);
  assert.deepEqual(Array.from({ length: 1000 }, other), drawn);
  assert.ok(drawn.every((value) => value >= 0 && value < 1));
  assert.ok(Math.abs(drawn.reduce((sum, value) => sum + value, 0) / 1000 - 0.5) < 0.03);
});
