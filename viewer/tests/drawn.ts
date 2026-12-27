/** What the tests of a drawn aircraft share: its colors, and the corners of a part of it. */
import assert from 'node:assert/strict';

import { BufferAttribute, BufferGeometry, Color, Mesh, Vector3 } from 'three/webgpu';
import type { Group } from 'three/webgpu';

import { finishesOf } from '../src/airframe/detail/parts.ts';
import type { AirframeColors } from '../src/airframe/materials.ts';

const gray = new Color(0.5, 0.5, 0.5);

/** Every part gray: these tests look at shapes. */
export const GRAY: AirframeColors = {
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
  detail: {
    rubber: gray,
    mount: gray,
    steel: gray,
    copper: gray,
    gold: gray,
    board: gray,
    connector: gray,
    label: gray,
    redWire: gray,
    redLamp: gray,
    greenLamp: gray,
    blueLamp: gray,
  },
};

export const GRAY_FINISHES = finishesOf(GRAY);

function vectorsIn(places: unknown): readonly Vector3[] {
  assert.ok(places instanceof BufferAttribute);
  return Array.from({ length: places.count }, (_, index) =>
    new Vector3().fromBufferAttribute(places, index),
  );
}

/** Every corner of `geometry`. */
export function corners(geometry: BufferGeometry): readonly Vector3[] {
  return vectorsIn(geometry.getAttribute('position'));
}

/** A corner of a part, about the part's own origin, and where the scene has it. */
export interface DrawnCorner {
  readonly own: Vector3;
  readonly drawn: Vector3;
}

/** The corners of the part of `vehicle` called `name`. */
export function cornersOf(vehicle: Group, name: string): readonly DrawnCorner[] {
  const mesh = vehicle.getObjectByName(name);
  assert.ok(mesh instanceof Mesh, name);
  mesh.updateMatrixWorld();
  const geometry: unknown = mesh.geometry;
  assert.ok(geometry instanceof BufferGeometry);
  return vectorsIn(geometry.getAttribute('position')).map((own) => ({
    own,
    drawn: own.clone().applyMatrix4(mesh.matrixWorld),
  }));
}

/** The volume a closed surface encloses: negative if its triangles face inward. */
export function volume(geometry: BufferGeometry): number {
  const index = geometry.getIndex();
  assert.ok(index !== null);
  const places = corners(geometry);
  let sum = 0;
  for (let first = 0; first < index.count; first += 3) {
    const [a, b, c] = [first, first + 1, first + 2].map((at) => places[index.getX(at)]);
    assert.ok(a !== undefined && b !== undefined && c !== undefined);
    sum += a.dot(b.clone().cross(c)) / 6;
  }
  return sum;
}
