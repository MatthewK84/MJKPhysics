/** A glTF model in place of an airframe's generated shape (#36). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Box3, Camera, Color, Light, Mesh, Vector3 } from 'three/webgpu';
import type { Group } from 'three/webgpu';

import { DRAW_CALL_BUDGET, buildAirframe } from '../../src/airframe/build.ts';
import type { AirframeColors } from '../../src/airframe/materials.ts';
import { loadModel, modelUrl } from '../../src/airframe/model.ts';
import type { AirframeShape } from '../../src/airframe/shape.ts';
import { toRenderPosition } from '../../src/frames.ts';
import type { NedVector } from '../../src/frames.ts';
import { testModel } from '../test-model.ts';
import type { TestModel } from '../test-model.ts';

const gray = new Color(0.5, 0.5, 0.5);
const COLORS: AirframeColors = {
  frame: {
    'carbon-fiber': gray,
    aluminum: gray,
    'circuit-board': gray,
    foam: gray,
    plastic: gray,
    composite: gray,
  },
  print: gray,
  trim: gray,
  motor: gray,
  battery: gray,
  propeller: gray,
  front: gray,
};

const REFERENCE: NedVector = [0.02, -0.01, 0.03];

const SHAPE: AirframeShape = {
  wings: [],
  surfaces: [],
  fuselages: [],
  frameMaterial: 'plastic',
  body: { center: [0, 0, 0], size: [0.12, 0.1, 0.03] },
  armWidthM: 0.02,
  motorDiameterM: 0.028,
  motorHeightM: 0.03,
  model: 'test.glb',
  reference: REFERENCE,
  massKg: 1,
  propellers: [
    {
      radiusM: 0.1,
      blades: 2,
      stations: [
        { radiusRatio: 0.2, chordRatio: 0.15, twistRad: 0.4 },
        { radiusRatio: 1, chordRatio: 0.05, twistRad: 0.1 },
      ],
      section: [
        [1, 0],
        [0.4, 0.08],
        [0, 0],
        [1, 0],
      ],
      rotors: [{ index: 0, hub: [0.2, 0.1, -0.05], axis: [0, 0, -1], spin: 'cw' }],
    },
  ],
};

async function loaded(contents: TestModel): Promise<Group> {
  const url = URL.createObjectURL(new Blob([testModel(contents)]));
  return loadModel('test.glb', { 'test.glb': url });
}

function count(group: Group): number {
  let meshes = 0;
  group.traverse((part) => {
    meshes += part instanceof Mesh ? 1 : 0;
  });
  return meshes;
}

void test('a model faces forward, its origin at the reference point, in meters', async () => {
  const vehicle = buildAirframe(SHAPE, COLORS, await loaded({})).group;
  vehicle.updateMatrixWorld(true);
  const model = vehicle.getObjectByName('model');
  assert.ok(model !== undefined);
  const bounds = new Box3().setFromObject(model, true);
  // 0.2 m ahead, 0.05 m to either side, from 0.05 m behind, and 0.01 m up.
  const [forward, right, down] = REFERENCE;
  const corners: readonly NedVector[] = [
    [forward - 0.05, right - 0.05, down],
    [forward + 0.2, right + 0.05, down - 0.01],
  ];
  const expected = new Box3().setFromPoints(
    corners.map((corner) => new Vector3(...toRenderPosition(corner))),
  );
  assert.ok(bounds.min.distanceTo(expected.min) < 1e-6, bounds.min.toArray().join());
  assert.ok(bounds.max.distanceTo(expected.max) < 1e-6, bounds.max.toArray().join());
});

void test('a model takes the place of every part but the propellers', async () => {
  const vehicle = buildAirframe(SHAPE, COLORS, await loaded({})).group;
  // The model's two parts, the hub, the blades and their blur.
  assert.equal(count(vehicle), 5);
  assert.ok(vehicle.getObjectByName('blades-cw') !== undefined);
  assert.equal(vehicle.getObjectByName('motor'), undefined);
  vehicle.traverse((part) => {
    assert.ok(!(part instanceof Mesh) || (part.castShadow && part.receiveShadow));
  });
});

void test('a model that would take the vehicle over its budget is refused', async () => {
  // The plate is one draw call; the hub, the blades and their blur are three.
  const most = await loaded({ arrows: DRAW_CALL_BUDGET - 4 });
  assert.equal(count(buildAirframe(SHAPE, COLORS, most).group), DRAW_CALL_BUDGET);
  const more = await loaded({ arrows: DRAW_CALL_BUDGET - 3 });
  assert.throws(() => buildAirframe(SHAPE, COLORS, more), /takes 11 draw calls, more than 10/);
});

void test('a missing model is refused, with the names that are there', () => {
  assert.throws(() => modelUrl({}, 'x.glb'), /no model called "x\.glb".*There: none\./);
  assert.throws(
    () => modelUrl({ 'b.glb': '', 'a.glb': '' }, 'toString'),
    /There: a\.glb, b\.glb\./,
  );
});

void test('a model that needs a file outside it is refused, and nothing is fetched', async () => {
  // Pictures need a browser: light.spec.ts.
  for (const bufferUrl of ['https://example.org/part.bin', '/part.bin', 'part.bin']) {
    await assert.rejects(loaded({ bufferUrl }), (error: unknown) => {
      assert.ok(error instanceof Error);
      assert.match(error.message, /test\.glb could not be read: it needs .*part\.bin/);
      return true;
    });
  }
});

void test('a file that is not a model is refused', async () => {
  const url = URL.createObjectURL(new Blob(['not a model']));
  await assert.rejects(
    loadModel('test.glb', { 'test.glb': url }),
    /The model test\.glb could not be read/,
  );
});

void test('a lamp and a camera in a model are left out', async () => {
  const model = await loaded({ studio: true });
  let kept = 0;
  model.traverse((part) => {
    assert.ok(!(part instanceof Light) && !(part instanceof Camera));
    kept += 1;
  });
  // The model, its scene, its shape and the shape's two parts.
  assert.equal(kept, 5);
});
