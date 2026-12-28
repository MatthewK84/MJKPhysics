/** Where trees and shrubs stand, what they are made of, and which are drawn (#63). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Frustum, Vector3 } from 'three/webgpu';

import { besideM } from '../../src/ground/marks.ts';
import { PATCHES, patchPoints, patchReader } from '../../src/ground/noise.ts';
import { eyeOf } from '../../src/plants/impostors.ts';
import { plantShape } from '../../src/plants/shapes.ts';
import { SPRAY_POINTS, sprayPoints } from '../../src/plants/sprays.ts';
import { Stand } from '../../src/plants/stand.ts';
import { SQUARE_M, plantsIn } from '../../src/plants/woods.ts';
import type { Growing, Plant } from '../../src/plants/woods.ts';

const patchAt = patchReader();
/** A plain, and a hillside that rises 1 m in 4. */
const PLAIN: Growing = { heightM: () => 0, patchAt, isPaved: true };
const HILLSIDE: Growing = { heightM: (north) => north / 4, patchAt, isPaved: false };

/** The plants within `squares` squares of the start. */
function around(ground: Growing, squares: number): readonly Plant[] {
  const line = Array.from({ length: 2 * squares }, (_, index) => index - squares);
  return line.flatMap((row) => line.flatMap((column) => plantsIn(ground, row, column)));
}

void test('patches are read as the graphics card reads their picture', () => {
  const points = patchPoints();
  const across = Math.sqrt(points.length);
  for (const [column, row] of [
    [0, 0],
    [17, 400],
    [511, 255],
  ] as const) {
    // The middle of that point of the picture, for patches of 7 m.
    const along = (index: number): number =>
      ((index + 0.5) / across - 7 * 7.31) * (7 * PATCHES) + 7 * PATCHES * 60;
    const read = patchAt(7, along(row), along(column));
    assert.ok(Math.abs(read - (points[row * across + column] ?? NaN)) < 0.005, String(read));
  }
  // Halfway between two points it is halfway between their values.
  const [low, middle, high] = [0, 0.4, 0.8].map((east) => patchAt(6.4, 3, east));
  assert.ok(Math.abs((middle ?? NaN) - ((low ?? NaN) + (high ?? NaN)) / 2) < 0.02);
});

void test('the same plants grow each time, each in its own square', () => {
  const plants = plantsIn(HILLSIDE, 5, -3);
  assert.deepEqual(plants, plantsIn(HILLSIDE, 5, -3));
  assert.ok(plants.length > 20);
  for (const { northM, eastM, groundM, heightM } of plants) {
    assert.equal(Math.floor(northM / SQUARE_M), 5);
    assert.equal(Math.floor(eastM / SQUARE_M), -3);
    assert.equal(groundM, northM / 4);
    assert.ok(heightM > 0.5 && heightM < 15);
  }
});

void test('woods are on hillsides, and few trees stand on the plain', () => {
  const pines = (ground: Growing): number =>
    around(ground, 6).filter(({ kind }) => kind === 'pine').length;
  const cells = (12 * 12) ** 2;
  assert.ok(pines(HILLSIDE) / cells > 0.3, String(pines(HILLSIDE)));
  assert.ok(pines(PLAIN) / cells < 0.01, String(pines(PLAIN)));
  assert.ok(pines(PLAIN) > 0);
});

void test('nothing stands around the start, on what is paved, or where aircraft take off', () => {
  for (const { kind, northM, eastM } of around(PLAIN, 9)) {
    assert.ok(Math.hypot(northM, eastM) >= (kind === 'pine' ? 80 : 30));
    assert.ok(besideM(northM, eastM) >= 8);
    assert.ok(kind === 'shrub' || Math.abs(northM) > 600 || eastM < -30 || eastM > 80);
  }
  assert.equal(besideM(0, 0), 0);
  assert.equal(besideM(205, 40), 5);
  assert.equal(besideM(-18, -19), 5);
});

void test('a plant is 1 high, stands on its foot and is no wider than a tree is', () => {
  for (const [kind, most, widest] of [
    ['pine', 800, 0.35],
    ['shrub', 100, 0.8],
  ] as const) {
    const shape = plantShape(kind);
    shape.computeBoundingBox();
    const { min, max } = shape.boundingBox ?? { min: new Vector3(), max: new Vector3() };
    assert.ok(Math.abs(max.y - 1) < 0.12, `${kind} ${String(max.y)}`);
    assert.ok(min.y > -0.2 && min.y < 0.05, `${kind} ${String(min.y)}`);
    assert.ok(Math.max(max.x, -min.x, max.z, -min.z) < widest, kind);
    assert.ok(shape.getAttribute('position').count / 3 < most, kind);
  }
});

void test('the picture of leaves has a rim with nothing in it', () => {
  const points = sprayPoints();
  const alphaAt = (column: number, row: number): number =>
    points[4 * (row * 2 * SPRAY_POINTS + column) + 3] ?? NaN;
  for (let index = 0; index < SPRAY_POINTS; index += 1) {
    for (const start of [0, SPRAY_POINTS]) {
      assert.equal(alphaAt(start, index), 0);
      assert.equal(alphaAt(start + SPRAY_POINTS - 1, index), 0);
      assert.equal(alphaAt(start + index, 0), 0);
      assert.equal(alphaAt(start + index, SPRAY_POINTS - 1), 0);
    }
  }
  const covered = points.filter((value, index) => index % 4 === 3 && value > 0).length;
  const share = covered / (2 * SPRAY_POINTS ** 2);
  assert.ok(share > 0.25 && share < 0.6, String(share));
});

void test('near plants are drawn whole, far ones flat, and between them both', () => {
  // A frustum of planes that everything is in front of.
  const everywhere = new Frustum();
  for (const plane of everywhere.planes) {
    plane.constant = 1e9;
  }
  const quality = { wholeM: 100, reachM: 400 };
  const eye = new Vector3(0, 10, 0);
  const { pine } = new Stand(HILLSIDE, quality).shown(eye, everywhere);
  const awayM = ({ eastM, groundM, northM }: Plant): number =>
    eye.distanceTo(new Vector3(eastM, groundM, -northM));
  const all = around(HILLSIDE, 7).filter(({ kind }) => kind === 'pine');
  const [whole, flat] = [new Set(pine.whole.map(nameOf)), new Set(pine.flat.map(nameOf))];
  for (const plant of all) {
    const away = awayM(plant);
    assert.ok(away > quality.wholeM || whole.has(nameOf(plant)), 'whole');
    const isFlat = away > 0.85 * quality.wholeM && away < quality.reachM;
    assert.ok(!isFlat || flat.has(nameOf(plant)), 'flat');
  }
  assert.ok(whole.size < flat.size);
  // Out of sight, plants are still there for their shadows, and their flat pictures are not.
  for (const plane of everywhere.planes) {
    plane.constant = -1e9;
  }
  const hidden = new Stand(HILLSIDE, quality).shown(eye, everywhere).pine;
  assert.equal(hidden.whole.length, pine.whole.length);
  assert.equal(hidden.flat.length, 0);
});

function nameOf({ northM, eastM }: Plant): string {
  return `${String(northM)} ${String(eastM)}`;
}

void test('pictures of a plant are taken from all around, level and from above', () => {
  assert.deepEqual(eyeOf(0, 0).toArray(), [1, 0, 0]);
  assert.ok(eyeOf(2, 0).distanceTo(new Vector3(0, 0, 1)) < 1e-12);
  assert.ok(Math.abs(eyeOf(3, 2).y - Math.sin(Math.PI / 3)) < 1e-12);
});
