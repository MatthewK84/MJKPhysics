/** The shape of the ground (#62): levels that meet, and heights that are the engine's. */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { mulberry32 } from '../../src/ground/random.ts';
import { TIERS, qualityOf } from '../../src/quality/tiers.ts';
import { Land, clearing } from '../../src/terrain/land.ts';
import type { Landscape } from '../../src/terrain/land.ts';
import { HALF, MOVES_FROM, movingFrom, patchesFor, planOf } from '../../src/terrain/levels.ts';
import type { Eye, LevelPlan, Patch } from '../../src/terrain/levels.ts';
import { MOST, squareGeometry } from '../../src/terrain/mesh.ts';
import { drawnPoint } from '../../src/terrain/shape.ts';
import type { GroundPoint } from '../../src/terrain/shape.ts';

const POINTS = 201;
const random = mulberry32(62);

/** A random height at each point: any gap between two levels would show. */
const ROUGH: Landscape = {
  southwest: [-1000, -1000],
  spacingM: 10,
  points: [POINTS, POINTS],
  heightsM: Float32Array.from({ length: POINTS * POINTS }, () => 100 * random()),
};
const land = new Land(ROUGH);
const CORNER = [Math.floor(POINTS / 2) - HALF, Math.floor(POINTS / 2) - HALF] as const;

const plans: readonly LevelPlan[] = TIERS.map((tier) => qualityOf(tier).ground.terrain).map(
  (terrain) => planOf(terrain.side, terrain.reach),
);

/** Places over the ground, some of them beyond it, from close by to high up. */
const eyes: readonly Eye[] = Array.from({ length: 4 }, (_, index) => ({
  row: POINTS * (1.6 * random() - 0.3),
  column: POINTS * (1.6 * random() - 0.3),
  above: 0.1 * 14 ** index,
}));

/** The points of `patch`, in rows from the south. */
function pointsOf(plan: LevelPlan, eye: Eye, patch: Patch): readonly GroundPoint[] {
  const line = Array.from({ length: plan.side + 1 }, (_, index) => index);
  return line.flatMap((up) => line.map((right) => drawnPoint(land, plan, eye, patch, [up, right])));
}

/** Corners of the triangles in a square of `side` cells, as places in `pointsOf`. */
function cornersOf(side: number): readonly (readonly [number, number, number])[] {
  const { index } = squareGeometry(side);
  assert.ok(index !== null);
  return Array.from({ length: index.count / 3 }, (_, triangle) => [
    index.getX(3 * triangle),
    index.getX(3 * triangle + 1),
    index.getX(3 * triangle + 2),
  ]);
}

/** More points than any picture here has. */
const MANY = 2 ** 25;

/** The edges that no other triangle of `patches` shares, by their ends. */
function openEdges(plan: LevelPlan, eye: Eye, patches: readonly Patch[]): readonly GroundPoint[][] {
  const [ids, points] = [new Map<string, number>(), new Array<GroundPoint>()];
  const idOf = (point: GroundPoint): number => {
    const key = `${String(point.row)},${String(point.column)},${String(point.heightM)}`;
    const id = ids.get(key) ?? points.push(point) - 1;
    ids.set(key, id);
    return id;
  };
  const corners = cornersOf(plan.side);
  const edges = new Set<number>();
  for (const patch of patches) {
    const own = pointsOf(plan, eye, patch).map(idOf);
    for (const [a, b, c] of corners.map((places) => places.map((place) => own[place] ?? 0))) {
      addEdges(edges, [a ?? 0, b ?? 0, c ?? 0]);
    }
  }
  return Array.from(edges, (edge) => [Math.floor(edge / MANY), edge % MANY] as const)
    .filter(([from, to]) => !edges.has(to * MANY + from))
    .map((ends) => ends.flatMap((end) => points[end] ?? []));
}

/** Adds a triangle's edges. Two points that have moved onto each other leave nothing of it. */
function addEdges(edges: Set<number>, [a, b, c]: readonly [number, number, number]): void {
  if (a === b || b === c || c === a) {
    return;
  }
  for (const edge of [a * MANY + b, b * MANY + c, c * MANY + a]) {
    assert.ok(!edges.has(edge), 'two triangles lie on each other');
    edges.add(edge);
  }
}

function isOnBorder(edge: readonly GroundPoint[]): boolean {
  const [row, column] = CORNER;
  return (
    [row, row + 2 * HALF].some((border) => edge.every((end) => end.row === border)) ||
    [column, column + 2 * HALF].some((border) => edge.every((end) => end.column === border))
  );
}

void test('the squares meet without a gap, wherever the camera is', () => {
  const [plan] = plans;
  assert.ok(plan !== undefined);
  for (const eye of eyes) {
    const open = openEdges(
      plan,
      eye,
      patchesFor(plan, CORNER, eye, () => true),
    );
    assert.ok(open.length > 0 && open.every(isOnBorder), 'there is a gap');
  }
});

void test('at every level of quality the points of a square have arrived where the next one begins', () => {
  for (const { side, reach } of plans) {
    // A square of the next level begins no nearer than `reach`, less its own diagonal, from the eye.
    assert.ok(reach * (2 * MOVES_FROM - 1) > 2 * side * Math.SQRT2);
  }
  // No picture has more squares than there is room for.
  const most = plans.map(
    (plan) => patchesFor(plan, CORNER, { row: 0, column: 0, above: 0 }, () => true).length,
  );
  assert.ok(Math.max(...most) <= MOST, String(most));
});

void test('near the camera the ground has its true height', () => {
  for (const plan of plans) {
    const eye = { row: 100.3, column: 99.6, above: 0.2 };
    const [exactTo] = movingFrom(plan, 0);
    const near = patchesFor(plan, CORNER, eye, () => true)
      .filter(({ level }) => level === 0)
      .flatMap((patch) => pointsOf(plan, eye, patch))
      .filter(({ row, column }) => Math.hypot(row - eye.row, column - eye.column) < exactTo - 1);
    assert.ok(near.length > 1000);
    assert.ok(near.every(({ row, column, heightM }) => heightM === land.pointM(row, column)));
  }
});

void test('between its points the ground is made of the two triangles that the engine has', () => {
  // The field and the heights are those of crates/mjk-contact/tests/terrain.rs.
  const heightsM = Float32Array.from([3, 4, 5, 7, 6, 11]);
  const field = new Land({ southwest: [10, 20], spacingM: 2, points: [2, 3], heightsM });
  for (const [north, east, wantedM] of [
    [0, 0, 3],
    [0, 4, 5],
    [2, 2, 6],
    [0.5, 1.5, 3 + 0.75 + 0.25 * 2],
    [1.5, 0.5, 3 + 0.75 * 4 - 0.25],
    [1, 3, 4 + 3.5],
  ] as const) {
    assert.ok(Math.abs(field.heightM(10 + north, 20 + east) - wantedM) < 1e-6);
  }
});

void test('beyond the last heights the ground goes down to a plain', () => {
  const far = land.heightM(9000, 0);
  assert.equal(far, land.rangeM[0]);
  const nearM = land.heightM(1010, 5);
  assert.ok(Math.abs(nearM - land.heightM(999.9, 5)) < 1);
});

void test('a flight over even ground has its clearing among the hills', () => {
  const spacingM = 50;
  const hills = { ...ROUGH, spacingM, southwest: [-5000, -5000] as const };
  const level = clearing({ north: 0, east: 0 }, hills);
  const slope = clearing({ north: 0.1, east: -0.2 }, hills);
  for (const [north, east] of [
    [0, 0],
    [640, -640],
    [-900, 100],
  ] as const) {
    assert.equal(level.heightM(north, east), 0);
  }
  assert.ok(Math.abs(slope.heightM(30, 20) - (0.1 * 30 - 0.2 * 20)) < 1e-6);
  const mapped = new Land(hills);
  for (const own of [level, slope]) {
    assert.equal(own.heightM(3000, 2000), mapped.heightM(3000, 2000));
  }
  assert.equal(clearing({ north: 0, east: 0 }).heightM(4321, 1234), 0);
});
