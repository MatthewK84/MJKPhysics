/** What is drawn around a flight: obstacles, a rope and its load, lost parts and a slope (#83). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Box3, Color, Group, InstancedMesh, Matrix4, Vector3 } from 'three/webgpu';
import type { Object3D } from 'three/webgpu';

import { buildAirframe } from '../../src/airframe/build.ts';
import type { AirframeShape, PropellerShape } from '../../src/airframe/shape.ts';
import type { NedVector } from '../../src/frames.ts';
import type { Loose, RotorTurn } from '../../src/interpolate.ts';
import { tilt } from '../../src/outdoors.ts';
import { buildLoose } from '../../src/scenery/loose.ts';
import { buildObstacles } from '../../src/scenery/obstacles.ts';
import { ropeCurve } from '../../src/scenery/rope.ts';
import type { SceneryShape, Solid, SolidKind } from '../../src/scenery/shape.ts';
import { GRAY } from '../drawn.ts';

const LEVEL = { north: 0, east: 0 };
const flat = (): number => 0;
const BARE: SceneryShape = { solids: [], rise: LEVEL };
const gray = new Color(0.5, 0.5, 0.5);
const OBSTACLES = { building: gray, pole: gray, trunk: gray, crown: gray, net: gray };
const LOOSE = { rope: gray, load: gray, vehicle: GRAY };

const PROPELLER: PropellerShape = {
  radiusM: 0.1,
  blades: 2,
  stations: [
    { radiusRatio: 0.2, chordRatio: 0.15, twistRad: 0.4 },
    { radiusRatio: 1, chordRatio: 0.1, twistRad: 0.1 },
  ],
  section: [
    [1, 0],
    [0.4, 0.08],
    [0, 0],
    [1, 0],
  ],
  rotors: [
    { index: 0, hub: [0.2, 0.2, -0.05], axis: [0, 0, -1], spin: 'cw' },
    { index: 1, hub: [-0.2, 0.2, -0.05], axis: [0, 0, -1], spin: 'ccw' },
  ],
};
const AIRFRAME: AirframeShape = {
  frameMaterial: 'plastic',
  body: { center: [0, 0, 0], size: [0.2, 0.1, 0.05] },
  armWidthM: 0.02,
  motorDiameterM: 0.03,
  motorHeightM: 0.03,
  battery: { center: [0, 0, 0.05], size: [0.1, 0.05, 0.03] },
  reference: [0, 0, 0],
  massKg: 1,
  propellers: [PROPELLER],
  wings: [],
  surfaces: [],
  fuselages: [],
};

function solid(kind: SolidKind, center: NedVector, size: NedVector): Solid {
  return { kind, center, size, attitude: [1, 0, 0, 0] };
}

function named(group: Object3D, name: string): Object3D {
  const found = group.getObjectByName(name);
  assert.ok(found !== undefined, name);
  return found;
}

/** The least and the greatest place of `object`, to the nearest millimeter: east, up and south. */
function extent(object: Object3D): readonly (readonly number[])[] {
  object.updateMatrixWorld(true);
  const { min, max } = new Box3().setFromObject(object, true);
  return [min, max].map((corner) => corner.toArray().map((at) => Math.round(at * 1000) / 1000 + 0));
}

function drop(points: readonly NedVector[]): number {
  return points.slice(1).reduce((sum, [x, y, z], index) => {
    const [a, b, c] = points[index] ?? [Number.NaN, 0, 0];
    return sum + Math.hypot(x - a, y - b, z - c);
  }, 0);
}

void test('obstacles are as large as what can be touched, and where it is', () => {
  const group = buildObstacles(
    {
      ...BARE,
      solids: [
        solid('building', [10, 20, -1.5], [4, 6, 3]),
        solid('pole', [0, 5, -3], [0.2, 0.2, 6]),
        solid('pole', [0, 9, -3], [0.2, 0.2, 6]),
        solid('trunk', [-8, 0, -2], [0.4, 0.4, 4]),
        solid('crown', [-8, 0, -4], [3, 3, 3]),
        solid('net', [3, 0, -1], [0.04, 8, 2]),
      ],
    },
    OBSTACLES,
  );
  assert.equal(group.children.length, 5, 'one mesh for each kind');
  assert.deepEqual(extent(named(group, 'building')), [
    [17, 0, -12],
    [23, 3, -8],
  ]);
  assert.deepEqual(extent(named(group, 'pole')), [
    [4.9, 0, -0.1],
    [9.1, 6, 0.1],
  ]);
  assert.deepEqual(extent(named(group, 'trunk')), [
    [-0.2, 0, 7.8],
    [0.2, 4, 8.2],
  ]);
  assert.deepEqual(extent(named(group, 'crown')), [
    [-1.5, 2.5, 6.5],
    [1.5, 5.5, 9.5],
  ]);
  assert.deepEqual(extent(named(group, 'net')), [
    [-4, 0, -3],
    [4, 2, -3],
  ]);
  assert.ok(group.children.every((mesh) => mesh.castShadow && mesh.receiveShadow));
  assert.equal(buildObstacles(BARE, OBSTACLES).children.length, 0);
});

void test('an obstacle turns clockwise as seen from above', () => {
  const quarter = { ...solid('building', [0, 0, -1], [4, 6, 2]) };
  const attitude = [Math.SQRT1_2, 0, 0, Math.SQRT1_2] as const;
  const group = buildObstacles({ ...BARE, solids: [{ ...quarter, attitude }] }, OBSTACLES);
  assert.deepEqual(extent(group), [
    [-2, 0, -3],
    [2, 2, 3],
  ]);
});

void test('a taut rope is straight, and a slack one as long as it is', () => {
  const [top, end]: readonly NedVector[] = [
    [0, 0, -5],
    [0, 0.6, -4.2],
  ];
  assert.ok(top !== undefined && end !== undefined);
  const taut = ropeCurve([top, end], 1, flat);
  assert.ok(Math.abs(drop(taut) - 1) < 1e-12);
  const slack = ropeCurve([top, end], 1.5, flat);
  assert.ok(Math.abs(drop(slack) - 1.5) < 1e-4, String(drop(slack)));
  assert.deepEqual([slack[0], slack.at(-1)], [top, end]);
  assert.ok(Math.max(...slack.map(([, , down]) => down)) > -4.2, 'it hangs below its ends');
});

void test('a slack rope lies on the ground, level or not', () => {
  const ends = [
    [0, 0, -0.2],
    [1, 0, -0.3],
  ] as const;
  const level = ropeCurve(ends, 3, flat);
  assert.equal(Math.max(...level.map(([, , down]) => down)), 0);
  const uphill = ropeCurve(ends, 3, (north) => 0.2 * north);
  assert.ok(uphill.every(([north, , down]) => down <= -0.2 * north));
  assert.ok(uphill.some(([north, , down]) => north > 0.3 && down === -0.2 * north));
});

/** What is loose when nothing is, except as `given`. */
function loose(given: Partial<Loose>): Loose {
  return { parts: [undefined, undefined, undefined], ...given };
}

void test('a load hangs on its rope, and neither is drawn without one', () => {
  const things = buildLoose(AIRFRAME, { ...BARE, load: [0.3, 0.2, 0.1], ropeM: 1 }, LOOSE, flat);
  const [rope, load] = [named(things.group, 'rope'), named(things.group, 'load')];
  things.show(loose({}));
  assert.deepEqual([rope.visible, load.visible], [false, false]);
  things.show(
    loose({
      rope: [
        [0, 0, -5],
        [0, 0, -4],
      ],
      load: { position: [0, 0, -3.95], attitude: [1, 0, 0, 0] },
    }),
  );
  assert.deepEqual([rope.visible, load.visible], [true, true]);
  assert.deepEqual(extent(load), [
    [-0.1, 3.9, -0.15],
    [0.1, 4, 0.15],
  ]);
  const [least, most] = extent(rope);
  assert.deepEqual([least?.[1], most?.[1]], [4, 5]);
  // A load without a size is a ball.
  const point = buildLoose(AIRFRAME, { ...BARE, ropeM: 1 }, LOOSE, flat);
  assert.deepEqual(extent(named(point.group, 'load'))[1], [0.05, 0.05, 0.05]);
});

/** How large what `mesh` draws at `place` is, over its real size. */
function scaleAt(mesh: Object3D, place: number): number {
  assert.ok(mesh instanceof InstancedMesh);
  const matrix = new Matrix4();
  mesh.getMatrixAt(place, matrix);
  return new Vector3().setFromMatrixScale(matrix).x;
}

void test('a propeller that comes off is drawn where it is, and no longer on its motor', () => {
  const vehicle = buildAirframe(AIRFRAME, GRAY);
  const things = buildLoose(AIRFRAME, { ...BARE, battery: [0.1, 0.05, 0.03] }, LOOSE, flat);
  const at = { position: [4, 0, -1], attitude: [1, 0, 0, 0] } as const;
  const turns: readonly RotorTurn[] = [
    { angleRad: 0, speedRadS: 0, isBare: false },
    { angleRad: 0, speedRadS: 0, isBare: true },
  ];
  vehicle.turn(turns, { openS: 0.001, readoutS: 0 });
  things.show(loose({ parts: [undefined, at, undefined] }));
  const hubs = named(vehicle.group, 'hubs');
  assert.deepEqual([scaleAt(hubs, 0), scaleAt(hubs, 1)], [1, 0]);
  assert.equal(scaleAt(named(vehicle.group, 'blur'), 1), 0);
  assert.equal(scaleAt(named(vehicle.group, 'blades-ccw'), 0), 0);
  assert.equal(scaleAt(named(vehicle.group, 'blades-cw'), 0), 1);
  const [gone, held] = [1, 0].map((index) =>
    named(things.group, `loose-propeller-${String(index)}`),
  );
  assert.ok(gone !== undefined);
  assert.deepEqual([gone.visible, held?.visible], [true, false]);
  const middle = new Box3().setFromObject(gone, true).getCenter(new Vector3());
  assert.ok(middle.distanceTo(new Vector3(0, 1, -4)) < 0.03, middle.toArray().join());
  vehicle.turn([], { openS: 0.001, readoutS: 0 });
  assert.equal(scaleAt(hubs, 1), 1, 'it is back when the time is turned back');
});

void test('a battery that comes off leaves its place', () => {
  const vehicle = buildAirframe(AIRFRAME, GRAY);
  const things = buildLoose(AIRFRAME, { ...BARE, battery: [0.1, 0.05, 0.03] }, LOOSE, flat);
  const [fixed, free] = [named(vehicle.group, 'battery'), named(things.group, 'loose-battery')];
  vehicle.holdBattery(false);
  things.show(
    loose({ parts: [undefined, undefined, { position: [1, 0, 0], attitude: [1, 0, 0, 0] }] }),
  );
  assert.deepEqual([fixed.visible, free.visible], [false, true]);
  // The same battery, 1 m ahead and as much higher as it hung below.
  const moved = [0, 0.05, -1] as const;
  extent(fixed).forEach((corner, end) => {
    corner.forEach((own, axis) => {
      const [now, by] = [extent(free)[end]?.[axis], moved[axis]];
      assert.ok(Math.abs((now ?? NaN) - own - (by ?? NaN)) < 1e-6);
    });
  });
  vehicle.holdBattery(true);
  assert.equal(fixed.visible, true);
  assert.equal(
    buildLoose(AIRFRAME, BARE, LOOSE, flat).group.getObjectByName('loose-battery'),
    undefined,
  );
});

void test('a slope rises to where it leads, about the start', () => {
  const ground = new Group();
  tilt(ground, { north: 0.3, east: -0.1 });
  const heightAt = (north: number, east: number): number => {
    const up = new Vector3(0, 1, 0).applyQuaternion(ground.quaternion);
    return -(up.x * east - up.z * north) / up.y;
  };
  assert.ok(Math.abs(heightAt(1, 0) - 0.3) < 1e-12);
  assert.ok(Math.abs(heightAt(0, 1) + 0.1) < 1e-12);
  tilt(ground, LEVEL);
  assert.deepEqual(ground.quaternion.toArray(), [0, 0, 0, 1]);
});
