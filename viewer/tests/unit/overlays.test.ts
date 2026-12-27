/** The numbers behind the debug overlays (#41): scales, colors, where a row has what, and trails. */
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { Color, Matrix3, Vector3 } from 'three/webgpu';

import type { AirframeShape } from '../../src/airframe/shape.ts';
import type { NedVector } from '../../src/frames.ts';
import { Arrows } from '../../src/overlays/arrows.ts';
import { columnsOf, vectorAt } from '../../src/overlays/columns.ts';
import { contrast, lightShownAs } from '../../src/overlays/paint.ts';
import { scalesOf } from '../../src/overlays/scales.ts';
import { Pieces, SLOTS_EACH } from '../../src/overlays/trail.ts';
import { History } from '../../src/time/history.ts';

/** A vehicle of this mass, with one rotor whose tip is half of `spanM` from the center. */
function vehicle(massKg: number, spanM: number): AirframeShape {
  const hub: NedVector = [spanM / 4, 0, 0];
  return {
    wings: [],
    surfaces: [],
    fuselages: [],
    frameMaterial: 'plastic',
    body: { center: [0, 0, 0], size: [0.1, 0.1, 0.1] },
    armWidthM: 0.01,
    motorDiameterM: 0.01,
    motorHeightM: 0.01,
    reference: [0, 0, 0],
    massKg,
    propellers: [
      {
        radiusM: spanM / 4,
        blades: 2,
        stations: [],
        section: [],
        rotors: [{ index: 0, hub, axis: [0, 0, -1], spin: 'cw' }],
      },
    ],
  };
}

void test('one meter is a round number, and the usual arrows are about as long as the vehicle', () => {
  const [large, small] = [vehicle(1.5, 0.75), vehicle(0.03, 0.14)];
  assert.deepEqual(scalesOf(large), { force: 20, drag: 1, moment: 0.5, velocity: 5 });
  for (const shape of [large, small]) {
    const { force, drag } = scalesOf(shape);
    const span = shape === large ? 0.75 : 0.14;
    const [first = ''] = force.toExponential().split('e');
    assert.ok(['1', '2', '5'].includes(first), first);
    const weightM = (shape.massKg * 9.8) / force;
    assert.ok(weightM <= span && weightM > 0.35 * span, String(weightM));
    assert.ok(drag < force / 5);
  }
});

/** What three.js's AgX tone mapping and the viewer's look make of `light` at this `exposure`. */
function shown(light: Color, exposure: number): Color {
  const matrix = (columns: readonly number[]): Matrix3 => new Matrix3().fromArray([...columns]);
  const seen = new Vector3(light.r, light.g, light.b).multiplyScalar(exposure);
  seen.applyMatrix3(
    matrix([0.6274, 0.0691, 0.0164, 0.3293, 0.9195, 0.088, 0.0433, 0.0113, 0.8956]),
  );
  seen.applyMatrix3(
    matrix([
      0.856627153315983, 0.137318972929847, 0.11189821299995, 0.0951212405381588, 0.761241990602591,
      0.0767994186031903, 0.0482516061458583, 0.101439036467562, 0.811302368396859,
    ]),
  );
  const curve = (part: number): number => {
    const share = (Math.log2(Math.max(part, 1e-10)) + 12.47393) / (4.026069 + 12.47393);
    return contrast(Math.min(Math.max(share, 0), 1));
  };
  seen.set(curve(seen.x), curve(seen.y), curve(seen.z));
  seen.applyMatrix3(
    matrix([
      1.1271005818144368, -0.1413297634984383, -0.14132976349843826, -0.11060664309660323,
      1.157823702216272, -0.11060664309660294, -0.016493938717834573, -0.016493938717834257,
      1.2519364065950405,
    ]),
  );
  const bright = (part: number): number => Math.max(part, 0) ** 2.2;
  seen.set(bright(seen.x), bright(seen.y), bright(seen.z));
  seen.applyMatrix3(
    matrix([1.6605, -0.1246, -0.0182, -0.5876, 1.1329, -0.1006, -0.0728, -0.0083, 1.1187]),
  );
  // A tenth more color about the gray, then contrast about mid-gray.
  const gray = 0.2126 * seen.x + 0.7152 * seen.y + 0.0722 * seen.z;
  const look = (part: number): number =>
    0.18 * (Math.max(gray + 1.1 * (part - gray), 0) / 0.18) ** 1.2;
  return new Color().setRGB(look(seen.x), look(seen.y), look(seen.z));
}

void test('the camera shows an overlay in the color of its token, in any daylight', () => {
  for (const exposure of [0.02, 0.05, 3]) {
    for (const color of [
      '#338ced',
      '#e76624',
      '#00a888',
      '#c08a10',
      '#d55181',
      '#e3e7ed',
      '#11161c',
    ]) {
      const seen = shown(lightShownAs(new Color(color), exposure), exposure);
      assert.equal(`#${seen.getHexString()}`, color);
    }
  }
});

void test('a vector is found by its names, and a missing field is refused', () => {
  const fields = [
    ...['north', 'east', 'down', 'velocity_north', 'velocity_east', 'velocity_down'],
    ...['drag_x', 'drag_y', 'drag_z', 'aero_moment_x', 'aero_moment_y', 'aero_moment_z'],
    ...['aero_force_north', 'aero_force_east', 'aero_force_down'],
    ...['position_setpoint_north', 'position_setpoint_east', 'position_setpoint_down'],
    ...['rotor_force_x_0', 'rotor_force_y_0', 'rotor_force_z_0'],
  ];
  const row = Float64Array.from(fields.keys());
  const columns = columnsOf(fields, 1);
  assert.deepEqual(vectorAt(row, columns.velocity), [3, 4, 5]);
  assert.deepEqual(vectorAt(row, columns.force), [12, 13, 14]);
  assert.deepEqual(
    columns.rotors.map((places) => vectorAt(row, places)),
    [[18, 19, 20]],
  );
  assert.throws(() => columnsOf(fields, 2), /no fields called rotor_force_x_1/);
});

void test('an arrow ends where its vector does, and one too short or not a number is not drawn', () => {
  const arrows = new Arrows(4, new Color());
  const [shafts, heads] = arrows.group.children;
  const count = (): readonly unknown[] =>
    [shafts, heads].map((mesh) => (mesh !== undefined && 'count' in mesh ? mesh.count : -1));
  const from = new Vector3(1, 2, 3);
  const color = new Color();
  arrows.begin(1);
  const tip = arrows.add({ from, vector: new Vector3(0, -0.5, 0), color, heads: 1 });
  assert.deepEqual(tip?.toArray(), [1, 1.5, 3]);
  // An edge and the color itself, of the shaft and of each head.
  assert.deepEqual(count(), [2, 2]);
  arrows.add({ from, vector: new Vector3(0.3, 0, 0), color, heads: 2 });
  assert.deepEqual(count(), [4, 6]);
  for (const vector of [new Vector3(0.001, 0, 0), new Vector3(Number.NaN, 0, 0)]) {
    assert.equal(arrows.add({ from, vector, color, heads: 1 }), undefined);
  }
  assert.deepEqual(count(), [4, 6]);
  arrows.begin(1);
  assert.deepEqual(count(), [0, 0]);
});

const AT = [1, 2, 3] as const;

/** A flight north at 1 m/s up to `lastMs`, or as `north` has it. */
function flown(lastMs: number, north = (timeMs: number): number => timeMs / 1000): History {
  const history = new History(10_000, 4, 0);
  const times = Array.from({ length: Math.floor(lastMs / 8) + 1 }, (_, slot) => slot * 8);
  history.add(Float64Array.from(times.flatMap((ms) => [ms / 1000, north(ms), 0, -2])));
  return history;
}

/** The two ends of the piece `piece`, on the screen's axes. */
function ends({ numbers }: Pieces, piece: number): readonly number[] {
  return [...numbers.subarray(piece * 6, piece * 6 + 6)].map(
    (value) => Math.round(value * 1e4) / 1e4,
  );
}

void test('a trail goes from piece to piece to the vehicle, and is written once', () => {
  const history = flown(1000);
  const pieces = new Pieces(history.slots, AT, undefined);
  assert.deepEqual(pieces.read(history, 100, [0.1, 0, -2]), [0, 3]);
  assert.deepEqual(ends(pieces, 1), [0, 2, -0.032, 0, 2, -0.064]);
  assert.deepEqual(ends(pieces, 3), [0, 2, -0.096, 0, 2, -0.1]);
  // Only the last piece changes, and those after it.
  assert.deepEqual(pieces.read(history, 200, [0.2, 0, -2]), [3, 6]);
  assert.deepEqual(ends(pieces, 3), [0, 2, -0.096, 0, 2, -0.128]);
});

void test('a trail forgets what was flown after the moment it goes back to', () => {
  const pieces = new Pieces(1251, AT, undefined);
  pieces.read(flown(1000), 1000, [1, 0, -2]);
  pieces.read(flown(1000), 320, [0.32, 0, -2]);
  // A pilot takes over there and flies back.
  const other = flown(1000, (ms) => (ms <= 320 ? ms / 1000 : 0.64 - ms / 1000));
  assert.deepEqual(pieces.read(other, 480, [0.16, 0, -2]), [10, 15]);
  assert.deepEqual(ends(pieces, 11), [0, 2, -0.288, 0, 2, -0.256]);
});

void test('a trail has a gap where there is no target, and dashes of one length', () => {
  const eachMs = SLOTS_EACH * 8;
  const history = flown(1000, (ms) => (ms < 5 * eachMs ? ms / 1000 : Number.NaN));
  const pieces = new Pieces(history.slots, AT, 2 * (eachMs / 1000) - 1e-9);
  pieces.read(history, 1000, [Number.NaN, Number.NaN, Number.NaN]);
  const drawn = Array.from({ length: 8 }, (_, piece) => (ends(pieces, piece)[1] ?? 0) > -10);
  assert.deepEqual(drawn, [true, true, false, false, false, false, false, false]);
});
