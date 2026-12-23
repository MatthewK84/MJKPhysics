/** An airframe's drawn shape, against the numbers it is made from (#36). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Color, InstancedMesh, Matrix4, Mesh, Vector3 } from 'three/webgpu';
import type { BufferGeometry, Group } from 'three/webgpu';

import { HUB, bladePoint, propellerGeometry } from '../../src/airframe/blade.ts';
import { DRAW_CALL_BUDGET, buildAirframe } from '../../src/airframe/build.ts';
import { frameGeometries } from '../../src/airframe/frame.ts';
import type { AirframeColors } from '../../src/airframe/materials.ts';
import { rotorsOf, spanM } from '../../src/airframe/shape.ts';
import type {
  AirframeShape,
  FrameMaterial,
  LandingGear,
  PropellerShape,
  RotorShape,
  Spin,
} from '../../src/airframe/shape.ts';
import { toRenderPosition } from '../../src/frames.ts';
import type { NedVector } from '../../src/frames.ts';

const SPINS: readonly Spin[] = ['cw', 'ccw'];
const MATERIALS: readonly FrameMaterial[] = [
  'carbon-fiber',
  'aluminum',
  'circuit-board',
  'foam',
  'plastic',
];
const GEARS: readonly (LandingGear | undefined)[] = [
  undefined,
  { kind: 'feet', heightM: 0.1 },
  { kind: 'skids', heightM: 0.2 },
];

const gray = new Color(0.5, 0.5, 0.5);
const COLORS: AirframeColors = {
  frame: {
    'carbon-fiber': gray,
    aluminum: gray,
    'circuit-board': gray,
    foam: gray,
    plastic: gray,
  },
  print: gray,
  trim: gray,
  motor: gray,
  battery: gray,
  propeller: gray,
  front: gray,
};

function rotor(index: number, forward: number, right: number, spin: Spin): RotorShape {
  return { index, hub: [forward, right, -0.06], axis: [0, 0, -1], spin };
}

const PROPELLER: PropellerShape = {
  radiusM: 0.12,
  blades: 2,
  stations: [
    { radiusRatio: 0.2, chordRatio: 0.15, twistRad: 0.4 },
    { radiusRatio: 0.6, chordRatio: 0.2, twistRad: 0.2 },
    { radiusRatio: 1, chordRatio: 0.05, twistRad: 0.1 },
  ],
  // A diamond, thicker above than below.
  section: [
    [1, 0],
    [0.4, 0.08],
    [0, 0],
    [0.4, -0.04],
    [1, 0],
  ],
  rotors: [
    rotor(0, 0.17, 0.17, 'ccw'),
    rotor(1, -0.17, -0.17, 'ccw'),
    rotor(2, 0.17, -0.17, 'cw'),
    rotor(3, -0.17, 0.17, 'cw'),
  ],
};

const SHAPE: AirframeShape = {
  frameMaterial: 'plastic',
  body: { center: [0, 0, 0], size: [0.12, 0.1, 0.03] },
  armWidthM: 0.02,
  motorDiameterM: 0.028,
  motorHeightM: 0.03,
  battery: { center: [0, 0, 0.04], size: [0.1, 0.04, 0.03] },
  reference: [0, 0, 0],
  propellers: [PROPELLER],
};

function near(actual: number, expected: number, within = 1e-6): void {
  assert.ok(Math.abs(actual - expected) <= within, `${String(actual)} is not ${String(expected)}`);
}

/** Corner `place` of `geometry`'s list of triangles. */
function corner(geometry: BufferGeometry, place: number): Vector3 {
  const index = geometry.getIndex()?.getX(place) ?? place;
  return new Vector3().fromBufferAttribute(geometry.getAttribute('position'), index);
}

/** The volume a closed surface encloses: negative if its triangles face inward. */
function volume(geometry: BufferGeometry): number {
  const corners = geometry.getIndex()?.count ?? 0;
  let sum = 0;
  for (let first = 0; first < corners; first += 3) {
    const [a, b, c] = [first, first + 1, first + 2].map((place) => corner(geometry, place));
    assert.ok(a !== undefined && b !== undefined && c !== undefined);
    sum += a.dot(b.cross(c)) / 6;
  }
  return sum;
}

function moveFirstRotor(shape: AirframeShape, by: NedVector): AirframeShape {
  const move = (moving: RotorShape): RotorShape =>
    moving.index === 0
      ? {
          ...moving,
          hub: [moving.hub[0] + by[0], moving.hub[1] + by[1], moving.hub[2] + by[2]],
        }
      : moving;
  return {
    ...shape,
    propellers: shape.propellers.map((propeller) => ({
      ...propeller,
      rotors: propeller.rotors.map(move),
    })),
  };
}

/** Where the propeller at `place` among those that turn `spin` is drawn. */
function drawnAt(vehicle: Group, spin: Spin, place: number): Vector3 {
  const mesh = vehicle.getObjectByName(`propellers-${spin}`);
  assert.ok(mesh instanceof InstancedMesh);
  const matrix = new Matrix4();
  mesh.getMatrixAt(place, matrix);
  return new Vector3().setFromMatrixPosition(matrix);
}

/** The middle of the motor nearest to `hub`, on the screen's axes. */
function motorMiddle(shape: AirframeShape, hub: NedVector): Vector3 {
  const geometry = frameGeometries(shape).get('motor');
  assert.ok(geometry !== undefined);
  const place = new Vector3(...toRenderPosition(hub));
  const corners = Array.from({ length: geometry.getAttribute('position').count }, (_, index) =>
    new Vector3().fromBufferAttribute(geometry.getAttribute('position'), index),
  ).filter((point) => point.distanceTo(place) < 0.06);
  assert.ok(corners.length > 0);
  return corners.reduce((sum, point) => sum.add(point), new Vector3()).divideScalar(corners.length);
}

void test('a blade has the chord and twist of each station, and leads with its rounded edge', () => {
  for (const spin of SPINS) {
    for (const station of PROPELLER.stations) {
      const [x, y, z] = bladePoint(station, [0, 0], PROPELLER.radiusM, spin);
      const [, aftY, aftZ] = bladePoint(station, [1, 0], PROPELLER.radiusM, spin);
      near(x, station.radiusRatio * PROPELLER.radiusM);
      near(Math.hypot(y - aftY, z - aftZ), station.chordRatio * PROPELLER.radiusM);
      near(Math.atan2(y - aftY, Math.abs(z - aftZ)), station.twistRad);
      // Turning about the thrust axis, up: the velocity of a point to the right of the hub.
      const turning = new Vector3(0, spin === 'ccw' ? 1 : -1, 0);
      const velocity = turning.cross(new Vector3(x, 0, 0));
      assert.ok(velocity.z * (z - aftZ) > 0, `${spin}: the leading edge is ahead`);
      const above = bladePoint(station, [0.4, 0.08], PROPELLER.radiusM, spin);
      const below = bladePoint(station, [0.4, -0.04], PROPELLER.radiusM, spin);
      assert.ok(above[1] > below[1], `${spin}: the suction side is up`);
    }
  }
});

void test('every surface faces outward', () => {
  // The hub is a prism with 24 sides; blades that face outward add their volume to it.
  const hubRadiusM = HUB.radius * PROPELLER.radiusM;
  const sides = 24;
  const hubArea = (sides / 2) * Math.sin((2 * Math.PI) / sides) * hubRadiusM ** 2;
  const hubVolume = hubArea * HUB.height * PROPELLER.radiusM;
  // The area of the diamond is half its chord times its thickness; integrated from root to tip.
  const middleArea = 0.5 * 0.12 * (0.2 * PROPELLER.radiusM) ** 2;
  for (const spin of SPINS) {
    const blades = volume(propellerGeometry(PROPELLER, spin)) - hubVolume;
    assert.ok(blades > middleArea * PROPELLER.radiusM * 0.5, spin);
    assert.ok(blades < middleArea * PROPELLER.radiusM * 2, spin);
  }
  for (const frameMaterial of MATERIALS) {
    for (const [kind, geometry] of frameGeometries({ ...SHAPE, frameMaterial })) {
      assert.ok(volume(geometry) > 0, `${frameMaterial}: ${kind}`);
    }
  }
});

void test('moving a rotor moves its motor, its arm and its propeller, and no other', () => {
  const by: NedVector = [0.03, -0.02, -0.01];
  const moved = moveFirstRotor(SHAPE, by);
  const offset = new Vector3(...toRenderPosition(by));
  const [before, after] = [buildAirframe(SHAPE, COLORS), buildAirframe(moved, COLORS)];
  const change = drawnAt(after, 'ccw', 0).sub(drawnAt(before, 'ccw', 0));
  near(change.distanceTo(offset), 0);
  near(drawnAt(after, 'ccw', 1).distanceTo(drawnAt(before, 'ccw', 1)), 0);
  near(drawnAt(after, 'cw', 0).distanceTo(drawnAt(before, 'cw', 0)), 0);
  const [first, second] = rotorsOf(SHAPE);
  const [movedFirst] = rotorsOf(moved);
  assert.ok(first !== undefined && second !== undefined && movedFirst !== undefined);
  const motor = motorMiddle(moved, movedFirst.hub).sub(motorMiddle(SHAPE, first.hub));
  near(motor.distanceTo(offset), 0);
  near(motorMiddle(moved, second.hub).distanceTo(motorMiddle(SHAPE, second.hub)), 0);
});

void test('propellers are where their thrust acts, and tilt with its direction', () => {
  const tilted: RotorShape = { index: 0, hub: [0.1, 0.2, -0.3], axis: [0.6, 0, -0.8], spin: 'cw' };
  const shape = { ...SHAPE, propellers: [{ ...PROPELLER, rotors: [tilted] }] };
  const vehicle = buildAirframe(shape, COLORS);
  near(drawnAt(vehicle, 'cw', 0).distanceTo(new Vector3(0.2, 0.3, -0.1)), 0);
  const mesh = vehicle.getObjectByName('propellers-cw');
  assert.ok(mesh instanceof InstancedMesh);
  const matrix = new Matrix4();
  mesh.getMatrixAt(0, matrix);
  const up = new Vector3(0, 1, 0).transformDirection(matrix);
  near(up.distanceTo(new Vector3(...toRenderPosition(tilted.axis))), 0);
  assert.equal(vehicle.getObjectByName('propellers-ccw'), undefined);
});

void test('the vehicle stands its landing gear height above the ground', () => {
  for (const landingGear of GEARS) {
    const shape = { ...SHAPE, ...(landingGear === undefined ? {} : { landingGear }) };
    const lowest = Math.min(
      ...[...frameGeometries(shape).values()].map((geometry) => {
        geometry.computeBoundingBox();
        return geometry.boundingBox?.min.y ?? Number.NaN;
      }),
    );
    const gearM = landingGear?.heightM;
    near(lowest, gearM === undefined ? -0.055 : -0.015 - gearM);
  }
});

void test('every material and landing gear stays inside the draw-call budget', () => {
  for (const frameMaterial of MATERIALS) {
    for (const landingGear of GEARS) {
      const gear = landingGear === undefined ? {} : { landingGear };
      const vehicle = buildAirframe({ ...SHAPE, frameMaterial, ...gear }, COLORS);
      assert.ok(vehicle.children.length <= DRAW_CALL_BUDGET);
      for (const child of vehicle.children) {
        assert.ok(child instanceof Mesh && !Array.isArray(child.material));
        assert.ok(child.castShadow && child.receiveShadow, child.name);
      }
    }
  }
});

void test('the span reaches from tip to tip', () => {
  near(spanM(SHAPE), 2 * (Math.hypot(0.17, 0.17, 0.06) + 0.12));
});
