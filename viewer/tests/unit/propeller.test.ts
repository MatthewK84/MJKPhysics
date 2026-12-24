/** Propellers that turn, and what is drawn of them (#37). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Color, InstancedMesh, Matrix4, Vector3 } from 'three/webgpu';

import { blurGeometry } from '../../src/airframe/blur.ts';
import { bladeSpacing, bladeWidth } from '../../src/airframe/coverage.ts';
import { buildPropellers } from '../../src/airframe/propeller.ts';
import type { Propellers } from '../../src/airframe/propeller.ts';
import type { PropellerShape } from '../../src/airframe/shape.ts';

const SHAPE: PropellerShape = {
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
    { index: 1, hub: [0.2, 0.1, -0.05], axis: [0, 0, -1], spin: 'cw' },
    { index: 0, hub: [-0.2, 0.1, -0.05], axis: [0, 0, -1], spin: 'ccw' },
  ],
};
const SPACING = bladeSpacing(SHAPE);
const AT_ONCE = { openS: 0.001, readoutS: 0 };

function meshOf({ meshes }: Propellers, name: string): InstancedMesh {
  const mesh = meshes.find((candidate) => candidate.name === name);
  assert.ok(mesh instanceof InstancedMesh, name);
  return mesh;
}

/** Where the first blade of the propeller called `name` points, on the screen's axes. */
function pointing(propellers: Propellers, name: string): Vector3 {
  const matrix = new Matrix4();
  meshOf(propellers, name).getMatrixAt(0, matrix);
  return new Vector3(1, 0, 0).transformDirection(matrix);
}

function near(actual: Vector3, expected: Vector3): void {
  assert.ok(actual.distanceTo(expected) < 1e-6, actual.toArray().join());
}

void test('blades turn to their own rotor angle, each its own way', () => {
  const propellers = buildPropellers(SHAPE, new Color());
  near(pointing(propellers, 'blades-cw'), new Vector3(1, 0, 0));
  const quarter = Math.PI / 2;
  const turns = [
    { angleRad: 40 * Math.PI + quarter / 3, speedRadS: 1 },
    { angleRad: quarter, speedRadS: 1 },
  ];
  propellers.turn(turns, AT_ONCE);
  // From the right: clockwise seen from above comes nearer, counterclockwise goes away.
  near(pointing(propellers, 'blades-cw'), new Vector3(0, 0, 1));
  near(pointing(propellers, 'blades-ccw'), new Vector3(Math.sqrt(3) / 2, 0, -0.5));
});

void test('only what shows is drawn: blades, both, or the blur', () => {
  const propellers = buildPropellers(SHAPE, new Color());
  const [blades, blur] = [meshOf(propellers, 'blades-cw'), meshOf(propellers, 'blur')];
  const width = bladeWidth(SHAPE, 0.075) / 0.075;
  const drawn = (sweepRad: number, readoutS = 0): readonly boolean[] => {
    const turn = { angleRad: 0.3, speedRadS: 1000 * sweepRad };
    propellers.turn([turn, turn], { ...AT_ONCE, readoutS });
    return [blades.visible, blur.visible, meshOf(propellers, 'hubs').visible];
  };
  assert.deepEqual(drawn(0), [true, false, true]);
  assert.deepEqual(drawn(0.6 * width), [true, true, true]);
  assert.deepEqual(drawn(1.01 * width), [false, true, true]);
  assert.deepEqual(drawn(3 * SPACING), [false, true, true]);
  // Solid blades can't bend, so a camera that reads row by row sees the blur alone.
  assert.deepEqual(drawn(0, 0.016), [false, true, true]);
});

void test('one rotor can show blades while another is a blur', () => {
  const propellers = buildPropellers(SHAPE, new Color());
  const [slow, fast] = [
    { angleRad: 1, speedRadS: 1 },
    { angleRad: 1, speedRadS: 5000 },
  ];
  propellers.turn([slow, fast], AT_ONCE);
  assert.equal(meshOf(propellers, 'blades-ccw').visible, true);
  assert.equal(meshOf(propellers, 'blades-cw').visible, false);
  const shown = meshOf(propellers, 'blur').geometry.getAttribute('shown');
  assert.deepEqual([shown.getX(0), shown.getX(1)], [1, 0]);
});

void test('the blur is a flat ring as wide as the blade everywhere, with a face up and one down', () => {
  const geometry = blurGeometry(SHAPE);
  const [position, width] = [geometry.getAttribute('position'), geometry.getAttribute('width')];
  for (let corner = 0; corner < position.count; corner += 1) {
    const atM = Math.hypot(position.getX(corner), position.getZ(corner));
    assert.equal(position.getY(corner), 0);
    assert.ok(atM < 0.1 + 1e-6);
    const inside = Math.max(0.003 + 1e-9, Math.min(atM, 0.1 - 1e-9));
    assert.ok(Math.abs(width.getX(corner) - bladeWidth(SHAPE, inside)) < 1e-6);
  }
  const [index, normal] = [geometry.getIndex(), geometry.getAttribute('normal')];
  assert.ok(index !== null);
  const facing = (first: number): number => {
    const corners = [0, 1, 2].map((place) => index.getX(first + place));
    const [a, b, c] = corners.map((corner) => new Vector3().fromBufferAttribute(position, corner));
    assert.ok(a !== undefined && b !== undefined && c !== undefined);
    const up = Math.sign(b.sub(a).cross(c.sub(a)).y);
    assert.ok(corners.every((corner) => normal.getY(corner) === up));
    return up;
  };
  const ways = Array.from({ length: index.count / 3 }, (_, triangle) => facing(3 * triangle));
  assert.equal(ways.filter((up) => up === 1).length, ways.length / 2);
  assert.equal(ways.filter((up) => up === -1).length, ways.length / 2);
});
