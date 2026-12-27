/** An airframe's small parts: that they are solid, the right size and in the right place. */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import type { BufferGeometry } from 'three/webgpu';

import { fitsBoard } from '../../src/airframe/detail/board.ts';
import { finished, lamp } from '../../src/airframe/detail/finish.ts';
import {
  circle,
  drum,
  placedAlong,
  plate,
  rectangle,
  roundedBlock,
  wire,
} from '../../src/airframe/detail/solids.ts';
import { frameGeometries } from '../../src/airframe/frame.ts';
import type { AirframeShape, FrameMaterial, RotorShape } from '../../src/airframe/shape.ts';
import type { NedVector } from '../../src/frames.ts';
import { GRAY, GRAY_FINISHES, corners, volume } from '../drawn.ts';

/** The most triangles the parts that don't turn may take: they are drawn again for every shadow map. */
const TRIANGLE_BUDGET = 40_000;

/** `actual` is within `share` of `expected`. */
function near(actual: number, expected: number, share: number): void {
  assert.ok(
    Math.abs(actual - expected) <= share * Math.abs(expected),
    `${String(actual)} is not ${String(expected)}`,
  );
}

/** The least and the greatest forward, right and down of `geometry`. */
function extent(geometry: BufferGeometry): { readonly low: NedVector; readonly high: NedVector } {
  const places = corners(geometry).map(({ x, y, z }): NedVector => [-z, x, -y]);
  const [low, high] = [Math.min, Math.max].map((most): NedVector => [
    most(...places.map(([forward]) => forward)),
    most(...places.map(([, right]) => right)),
    most(...places.map(([, , down]) => down)),
  ]);
  assert.ok(low !== undefined && high !== undefined);
  return { low, high };
}

function sameWithin(actual: NedVector, expected: NedVector, withinM: number): void {
  const off = Math.hypot(actual[0] - expected[0], actual[1] - expected[1], actual[2] - expected[2]);
  assert.ok(off <= withinM, `${actual.join(' ')} is not ${expected.join(' ')}`);
}

void test('a plate is as thick as its sheet, where its outline is, and open at its holes', () => {
  const outline = rectangle([0.1, 0.02], [0.2, 0.1], 0.01);
  const hole = circle([0.1, 0.02], 0.02, 64);
  for (const holes of [[], [hole], [[...hole].reverse()]]) {
    const sheet = plate({ outline, holes, down: 0.3, thicknessM: 0.004 });
    const area = 0.2 * 0.1 - (4 - Math.PI) * 0.01 ** 2 - holes.length * Math.PI * 0.02 ** 2;
    near(volume(sheet), area * 0.004, 0.002);
    const { low, high } = extent(sheet);
    sameWithin(low, [0, -0.03, 0.298], 1e-6);
    sameWithin(high, [0.2, 0.07, 0.302], 1e-6);
  }
});

void test('broken edges stay inside the size asked for', () => {
  const { low, high } = extent(
    roundedBlock({ center: [1, 2, 3], size: [0.2, 0.1, 0.05] }, 0.02, 0.005),
  );
  sameWithin(low, [0.9, 1.95, 2.975], 1e-6);
  sameWithin(high, [1.1, 2.05, 3.025], 1e-6);
});

void test('turned parts and wires face outward, and lie along their axis', () => {
  const up = drum([0, 0, 0], [0, 0, -1], 0.1, 0.05, 64);
  near(volume(up), Math.PI * 0.05 ** 2 * 0.1, 0.02);
  sameWithin(extent(up).low, [-0.05, -0.05, -0.1], 1e-4);
  const ahead = extent(drum([0.2, 0, 0], [1, 0, 0], 0.1, 0.05, 64));
  sameWithin(ahead.high, [0.3, 0.05, 0.05], 1e-4);
  const straight = wire(
    [
      [0, 0, 0],
      [0.1, 0, 0],
      [0.2, 0, 0],
    ],
    0.01,
  );
  assert.ok(volume(straight) > 0);
  sameWithin(extent(straight).high, [0.2, 0.01, 0.01], 0.002);
});

void test('a part made along the forward axis is laid from one place to another', () => {
  const bar = roundedBlock({ center: [0.05, 0, 0], size: [0.1, 0.01, 0.01] }, 0.001);
  const { low, high } = extent(placedAlong(bar, [1, 1, 0], [1, 5, 0]));
  sameWithin(low, [0.995, 1, -0.005], 1e-6);
  sameWithin(high, [1.005, 1.1, 0.005], 1e-6);
});

void test('every corner of a small part carries its finish', () => {
  const geometry = finished(drum([0, 0, 0], [0, 0, -1], 1, 1), lamp(GRAY.motor, 60));
  const [color, finish] = ['finishColor', 'finish'].map((name) => geometry.getAttribute(name));
  const { count } = geometry.getAttribute('position');
  assert.ok(color?.count === count && finish?.count === count);
  assert.equal(color.getY(count - 1), GRAY.motor.g);
  assert.equal(finish.getZ(count - 1), 60);
});

const HUB_M = 0.0325;

function rotor(index: number, forward: number, right: number): RotorShape {
  return { index, hub: [forward, right, 0], axis: [0, 0, -1], spin: index < 2 ? 'cw' : 'ccw' };
}

function quadrotor(frameMaterial: FrameMaterial, reachM: number, bodyM: number): AirframeShape {
  return {
    wings: [],
    surfaces: [],
    fuselages: [],
    frameMaterial,
    body: { center: [0, 0, 0.01], size: [bodyM, bodyM, 0.0016] },
    armWidthM: 0.008,
    motorDiameterM: 0.007,
    motorHeightM: 0.016,
    battery: { center: [0, 0, 0.0057], size: [0.03, 0.02, 0.007] },
    landingGear: { kind: 'feet', heightM: 0.0167 },
    reference: [0, 0, 0],
    massKg: 0.03,
    propellers: [
      {
        radiusM: 0.0225,
        blades: 2,
        stations: [
          { radiusRatio: 0.2, chordRatio: 0.15, twistRad: 0.4 },
          { radiusRatio: 1, chordRatio: 0.1, twistRad: 0.1 },
        ],
        section: [
          [1, 0],
          [0, 0],
          [1, 0],
        ],
        rotors: [
          rotor(0, reachM, reachM),
          rotor(1, -reachM, -reachM),
          rotor(2, reachM, -reachM),
          rotor(3, -reachM, reachM),
        ],
      },
    ],
  };
}

const PALM = quadrotor('circuit-board', HUB_M, 0.034);

void test('a circuit board with a motor at each corner is drawn as one, at its own scale', () => {
  assert.ok(fitsBoard(PALM));
  for (const scale of [1, 2]) {
    const shape = quadrotor('circuit-board', scale * HUB_M, 0.034);
    const board = frameGeometries(shape, GRAY_FINISHES).get('frame');
    assert.ok(board !== undefined);
    const { low, high } = extent(board);
    // The arms of the datasheet's drawing end 28.7 mm out.
    near(high[0], scale * 0.0287, 0.01);
    near(low[1], scale * -0.0287, 0.01);
    near(high[2], 0.0108, 0.01);
  }
});

void test('a board whose rotors are elsewhere gets arms instead', () => {
  const propellers = PALM.propellers.map((kind) => ({
    ...kind,
    rotors: [...kind.rotors.slice(0, 3), rotor(3, -0.05, HUB_M)],
  }));
  const moved: AirframeShape = { ...PALM, propellers };
  assert.ok(!fitsBoard(moved) && !fitsBoard({ ...PALM, frameMaterial: 'plastic' }));
  const frame = frameGeometries(moved, GRAY_FINISHES).get('frame');
  assert.ok(frame !== undefined);
  near(extent(frame).low[0], -0.05, 0.1);
});

void test('every kind of frame is light enough to draw for each shadow map', () => {
  for (const frameMaterial of ['carbon-fiber', 'circuit-board', 'plastic'] as const) {
    const parts = frameGeometries(quadrotor(frameMaterial, HUB_M, 0.034), GRAY_FINISHES);
    const triangles = [...parts.values()].reduce(
      (sum, geometry) => sum + (geometry.getIndex()?.count ?? 0) / 3,
      0,
    );
    assert.ok(triangles < TRIANGLE_BUDGET, `${frameMaterial}: ${String(triangles)}`);
  }
});
