/** What the engineering view makes of the engine's loads (#68): the air's way, colors, places and scales. */
import assert from 'node:assert/strict';
import { test } from 'node:test';
import { Color, Vector3 } from 'three/webgpu';
import type { Mesh } from 'three/webgpu';

import type { AirframeShape, WingSection, WingShape } from '../../src/airframe/shape.ts';
import { Disks } from '../../src/loading/disks.ts';
import { highestOf } from '../../src/loading/highest.ts';
import type { DiskLoads, Loads, LoadingShape, StripLoads } from '../../src/loading/loads.ts';
import { Ramp } from '../../src/loading/ramp.ts';
import { loadScalesOf, MOST_ANGLE_RAD } from '../../src/loading/scales.ts';
import { BEHIND, NUMBERS_EACH, axialMS, streamline } from '../../src/loading/streamlines.ts';
import { angleShare, liftTop, threadOf } from '../../src/loading/wing.ts';

const LAYOUT: LoadingShape = { rotors: 1, rings: 2, sectors: 4, strips: 3 };
const EACH = LAYOUT.rings * LAYOUT.sectors;

/** A level rotor in air that goes `axial` and `edgewise`, whose wash is `induced` everywhere. */
function disk(axial: number, edgewise: number, induced: number): DiskLoads {
  return {
    rootM: 0.02,
    tipM: 0.1,
    trailing: [-1, 0, 0],
    advancing: [0, 1, 0],
    axialMS: axial,
    edgewiseMS: edgewise,
    pressurePa: Float64Array.from({ length: EACH }, (_, sector) => 10 * (sector + 1)),
    inducedMS: new Float64Array(EACH).fill(induced),
  };
}

/** A point of a line of the air. */
interface FlowPoint {
  readonly at: readonly [trailing: number, advancing: number, down: number];
  readonly speedMS: number;
}

/** The points of the line through `own` at `radius` and in `sector`, along the air. */
function flowLine(own: DiskLoads, radius: number, sector: number): readonly FlowPoint[] {
  const [before = [], behind = []] = streamline(own, radius, sector, LAYOUT.sectors).map((line) =>
    Array.from({ length: line.length / NUMBERS_EACH }, (_, index): FlowPoint => {
      const [trailing = 0, advancing = 0, down = 0, speedMS = 0] = line.slice(index * NUMBERS_EACH);
      return { at: [trailing, advancing, down], speedMS };
    }),
  );
  // Both begin with the point in the disk.
  assert.deepEqual(before[0], behind[0]);
  return [...before.slice(1).reverse(), ...behind];
}

function near(own: number, other: number, within: number, what: string): void {
  assert.ok(Math.abs(own - other) <= within, `${what}: ${String(own)}, not ${String(other)}`);
}

void test('air far above a hovering rotor stands, and far below it is twice as fast as in the disk', () => {
  near(axialMS(0, 5, -1e3), 0, 1e-3, 'above');
  near(axialMS(0, 5, 0), 5, 0, 'in the disk');
  near(axialMS(0, 5, 1e3), 10, 1e-3, 'below');
});

void test('a streamtube carries as much air everywhere', () => {
  for (const own of [disk(0, 0, 5), disk(3, 0, 5), disk(20, 0, 1)]) {
    const line = flowLine(own, 0.9, 1);
    assert.ok(line.length > 20);
    for (const { at, speedMS } of line) {
      const area = at[0] ** 2 + at[1] ** 2;
      near(area * speedMS, 0.81 * (own.axialMS + 5 * (own.axialMS === 20 ? 0.2 : 1)), 1e-9, 'flow');
    }
    const depths = line.map(({ at }) => at[2]);
    assert.ok(depths.every((depth, index) => index === 0 || depth > (depths[index - 1] ?? 0)));
  }
});

void test('wind across the disk carries the wash with it', () => {
  const line = flowLine(disk(0, 10, 2), 0.5, 0);
  const [first, last] = [line[0], line.at(-1)];
  assert.ok(first !== undefined && last !== undefined);
  // Pieces are as long as each other along the air, which goes mostly to the trailing side.
  assert.ok(last.at[0] > 0.9 * BEHIND && last.at[2] < 0.4 * BEHIND);
  assert.ok(first.at[0] < 0);
  near(last.speedMS, Math.hypot(10, axialMS(0, 2, last.at[2])), 1e-12, 'speed');
});

void test('no line is drawn where the model has no answer', () => {
  // Sinking into its own wake: up through the far wake, down through the disk.
  assert.deepEqual(flowLine(disk(-3, 0, 5), 0.9, 0).length > 0, true);
  assert.deepEqual(flowLine(disk(-9, 0, 5), 0.9, 0), []);
  assert.deepEqual(flowLine(disk(0, 0, 0), 0.9, 0), []);
});

void test('a color stands for its share of the scale, and what is past the end has the last', () => {
  const colors = [0, 0.5, 1].map((part) => new Color(part, part, part));
  const ramp = new Ramp(colors, 1);
  const lights = [0, 0.2, 0.4, 0.6, 0.8, 1].map((share) => ramp.at(share).g);
  assert.ok(lights.every((light, index) => index === 0 || light > (lights[index - 1] ?? 0)));
  assert.deepEqual(ramp.at(7), ramp.at(1));
  assert.deepEqual(ramp.at(-7), ramp.at(0));
});

void test('each sector of a disk is where its thrust is, and in the color of it', () => {
  const ramp = new Ramp([new Color(0, 0, 0), new Color(1, 1, 1)], 1);
  const disks = new Disks(LAYOUT, [[1, 0, -0.5]]);
  const own = disk(0, 0, 5);
  disks.show([own], ramp, 80);
  const mesh = disks.group.children[0] as Mesh;
  const [places, lights] = ['position', 'light'].map((name) => mesh.geometry.getAttribute(name));
  assert.ok(places !== undefined && lights !== undefined);
  const corners = places.count / EACH;
  own.pressurePa.forEach((pressure, sector) => {
    const middle = new Vector3();
    for (let corner = sector * corners; corner < (sector + 1) * corners; corner += 1) {
      middle.add(new Vector3().fromBufferAttribute(places, corner).applyMatrix4(mesh.matrix));
      near(lights.getY(corner), ramp.at(pressure / 80).g, 1e-6, 'light');
    }
    middle.divideScalar(corners).sub(new Vector3(0, 0.506, -1));
    // On the screen's axes: forward is -z, right is x. The sectors go from behind to the right.
    const angle = (2 * Math.PI * (sector % LAYOUT.sectors)) / LAYOUT.sectors;
    const reach = Math.hypot(middle.x, middle.z);
    near(middle.x / reach, Math.sin(angle), 1e-6, 'right');
    near(middle.z / reach, Math.cos(angle), 1e-6, 'behind');
    assert.ok(sector < LAYOUT.sectors ? reach < 0.06 : reach > 0.06);
  });
  disks.show([undefined], ramp, 80);
  assert.equal(mesh.visible, false);
});

void test('the wing carries its lift upward, and its threads go with the air', () => {
  const strip: StripLoads = { place: [0.1, 1, 0], liftNM: 30, alphaRad: 0.1 };
  assert.deepEqual(liftTop(strip, 100), [0.1, 1, -0.3]);
  const [start, [x, y, z]] = threadOf(strip, 1);
  assert.deepEqual(start, [0.1, 1, -0.25]);
  near(x, 0.1 - Math.cos(0.1), 1e-15, 'back');
  near(y, 1, 0, 'side');
  // The nose is above the air's way, so the air rises toward the trailing edge.
  near(z, -0.25 - Math.sin(0.1), 1e-15, 'up');
  assert.deepEqual(
    [-1, 0, 1].map((part) => angleShare(part * MOST_ANGLE_RAD)),
    [0, 0.5, 1],
  );
});

/** An aircraft of 1 kg with one rotor of 0.1 m² and, if it has one, a wing. */
function aircraft(spanM: number | undefined): AirframeShape {
  const end = (y: number): WingSection => ({
    leadingEdge: [0, y, 0],
    aft: [-0.2, 0, 0],
    up: [0, 0, -0.2],
  });
  const wing = (span: number): WingShape => ({
    section: [],
    strips: [{ ends: [end(-span / 2), end(span / 2)] }],
  });
  return {
    surfaces: [],
    fuselages: [],
    frameMaterial: 'plastic',
    body: { center: [0, 0, 0], size: [0.1, 0.1, 0.1] },
    armWidthM: 0.01,
    motorDiameterM: 0.01,
    motorHeightM: 0.01,
    reference: [0, 0, 0],
    massKg: 1,
    propellers: [
      {
        radiusM: Math.sqrt(0.1 / Math.PI),
        blades: 2,
        stations: [],
        section: [],
        rotors: [{ index: 0, hub: [0, 0, 0], axis: [0, 0, -1], spin: 'cw' }],
      },
    ],
    wings: spanM === undefined ? [] : [wing(spanM)],
  };
}

void test('scales are round, and hold what an aircraft usually carries', () => {
  const hovers = loadScalesOf(aircraft(undefined));
  // It hovers at 98 Pa, and 12.6 m/s is the air far below it.
  assert.deepEqual([hovers.pressurePa, hovers.speedMS], [200, 20]);
  const flies = loadScalesOf(aircraft(2));
  // On its wing it needs a tenth of that, and flies at 20 m/s. 4.9 N/m of lift are at most 0.2 m high.
  assert.deepEqual(flies, { pressurePa: 20, speedMS: 50, liftNM: 50 });
});

void test('the list has the highest number of each kind, and none without loads', () => {
  const strips: StripLoads[] = [4, 9, 5].map((liftNM) => ({
    place: [0, 0, 0],
    liftNM,
    alphaRad: liftNM / 100,
  }));
  const loads: Loads = { rotors: [disk(0, 0, 5), undefined], wing: { widthM: 1, strips } };
  assert.equal(highestOf('disks', loads), 80);
  assert.equal(highestOf('flow', loads), 5);
  assert.equal(highestOf('lift', loads), 9);
  near(highestOf('tufts', loads), 5.157, 1e-3, 'angle');
  assert.ok(Number.isNaN(highestOf('lift', { ...loads, wing: undefined })));
  assert.ok(Number.isNaN(highestOf('disks', undefined)));
});
