/** Wings, control surfaces and fuselages, against the numbers they are drawn from (#52). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { Mesh, Vector3 } from 'three/webgpu';
import type { BufferGeometry } from 'three/webgpu';

import { DRAW_CALL_BUDGET, buildAirframe } from '../../src/airframe/build.ts';
import { frameGeometries } from '../../src/airframe/frame.ts';
import { fuselageGeometry } from '../../src/airframe/fuselage.ts';
import { filling } from '../../src/airframe/loft.ts';
import { hasWings, spanM } from '../../src/airframe/shape.ts';
import type {
  AirframeShape,
  FrameMaterial,
  SectionPoint,
  WingSection,
  WingShape,
} from '../../src/airframe/shape.ts';
import { controlSurface, cut, fixedWings, sectionPlace } from '../../src/airframe/wing.ts';
import { toRenderPosition } from '../../src/frames.ts';
import type { NedVector } from '../../src/frames.ts';
import { surfaceLine } from '../../src/overlays/surface-line.ts';
import { GRAY, GRAY_FINISHES, corners, cornersOf } from '../drawn.ts';

const DEG = Math.PI / 180;

/** Flat-sided: 0.1 chords thick at 0.4 chords, and nothing at either end. Its area is 0.05. */
const DIAMOND: readonly SectionPoint[] = [
  [1, 0],
  [0.4, 0.05],
  [0, 0],
  [0.4, -0.05],
  [1, 0],
];
const HINGE = 0.7;
/** Half of the thickness at the hinge, in chords. */
const HALF = 0.025;

/** A section 0.5 m long, `right` of the middle, that faces forward. */
function sectionAt(right: number): WingSection {
  return { leadingEdge: [0.2, right, 0], aft: [-0.5, 0, 0], up: [0, 0, -0.5] };
}

/** A half wing 1 m long on one `side`: plain for 0.4 m, then with a control surface. */
function half(side: 1 | -1, surface: number): WingShape {
  const [root, middle, tip] = [0, 0.4, 1].map((right) => sectionAt(side * right));
  assert.ok(root !== undefined && middle !== undefined && tip !== undefined);
  return {
    section: DIAMOND,
    strips: [{ ends: [root, middle] }, { ends: [middle, tip], flap: { surface, hinge: HINGE } }],
  };
}

const limits = { minRad: -0.4, maxRad: 0.4 };
const AIRCRAFT: AirframeShape = {
  frameMaterial: 'foam',
  body: { center: [0, 0, 0], size: [9, 9, 9] },
  armWidthM: 1,
  motorDiameterM: 0.04,
  motorHeightM: 0.05,
  reference: [0, 0, 0],
  massKg: 3,
  propellers: [
    {
      radiusM: 0.15,
      blades: 2,
      stations: [
        { radiusRatio: 0.2, chordRatio: 0.15, twistRad: 0.4 },
        { radiusRatio: 1, chordRatio: 0.05, twistRad: 0.1 },
      ],
      section: DIAMOND,
      // It pushes from behind.
      rotors: [{ index: 0, hub: [-0.4, 0, 0], axis: [1, 0, 0], spin: 'cw' }],
    },
  ],
  wings: [half(1, 1), half(-1, 0)],
  surfaces: [
    { index: 0, name: 'left', hinge: [-0.15, -0.4, 0], axis: [0, 1, 0], ...limits },
    { index: 1, name: 'right', hinge: [-0.15, 0.4, 0], axis: [0, 1, 0], ...limits },
  ],
  fuselages: [
    [
      { center: [0.3, 0, 0], widthM: 0.1, heightM: 0.06 },
      { center: [-0.3, 0, 0], widthM: 0.1, heightM: 0.06 },
    ],
  ],
};

function near(actual: number, expected: number, within = 1e-6): void {
  assert.ok(Math.abs(actual - expected) <= within, `${String(actual)} is not ${String(expected)}`);
}

/** The volume inside the closed `geometry`; negative if it faces inward. */
function volume(geometry: BufferGeometry): number {
  const [places, index] = [corners(geometry), geometry.getIndex()];
  assert.ok(index !== null);
  let sum = 0;
  for (let first = 0; first < index.count; first += 3) {
    const [a, b, c] = [0, 1, 2].map((next) => places[index.getX(first + next)]);
    assert.ok(a !== undefined && b !== undefined && c !== undefined);
    sum += a.dot(b.clone().cross(c)) / 6;
  }
  return sum;
}

/** The corners of the control surface called `name`, in the scene, at `angles`. */
function deflected(name: string, angles: readonly number[]): readonly Vector3[] {
  const vehicle = buildAirframe(AIRCRAFT, GRAY);
  vehicle.deflect(angles);
  return cornersOf(vehicle.group, name).map(({ drawn }) => drawn);
}

void test('a section is cut at the hinge, and the part that turns is round there', () => {
  const { fixed, turning } = cut(DIAMOND, HINGE);
  assert.deepEqual(fixed.slice(1, -1), DIAMOND.slice(1, -1));
  for (const [end, up] of [
    [fixed[0], HALF],
    [fixed.at(-1), -HALF],
  ] as const) {
    assert.ok(end !== undefined);
    near(end[0], HINGE, 1e-15);
    near(end[1], up, 1e-15);
  }
  assert.deepEqual([turning[0], turning.at(-1)], [DIAMOND[0], DIAMOND.at(-1)]);
  const nose = turning.filter(([aft]) => aft < HINGE - 1e-9);
  assert.equal(nose.length, 7);
  for (const [aft, up] of nose) {
    // Just outside the circle about the hinge, so that nothing shows beside it.
    const radius = Math.hypot(aft - HINGE, up);
    assert.ok(radius >= HALF && radius < 1.02 * HALF, String(radius));
  }
  // All of it turns if the hinge is at the front.
  assert.deepEqual(cut(DIAMOND, 0), { fixed: [], turning: DIAMOND });
});

void test('an outline is filled with triangles that all face one way', () => {
  const corner = [
    [0, 0],
    [2, 0],
    [2, 1],
    [1, 1],
    [1, 2],
    [0, 2],
  ] as const;
  for (const outline of [corner, corner.toReversed()]) {
    const index = filling(outline);
    assert.equal(index.length, 12);
    let area = 0;
    for (let first = 0; first < index.length; first += 3) {
      const [a, b, c] = [0, 1, 2].map((next) => outline[index[first + next] ?? -1]);
      assert.ok(a !== undefined && b !== undefined && c !== undefined);
      const twice = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
      assert.ok(twice > 0);
      area += twice / 2;
    }
    near(area, 3, 1e-15);
  }
});

void test('wings are closed, face outward, and have the volume of their sections', () => {
  // The part behind the hinge is a triangle, and its nose a half circle.
  const behind = 0.3 * HALF;
  const chordSquared = 0.25;
  const fixed = fixedWings(AIRCRAFT).map(volume);
  assert.equal(fixed.length, 4);
  const plain = 0.05 * chordSquared * 0.4;
  const front = (0.05 - behind) * chordSquared * 0.6;
  for (const [place, expected] of [plain, front, plain, front].entries()) {
    near(fixed[place] ?? 0, expected, 1e-9);
  }
  const nose = (Math.PI * HALF * HALF) / 2;
  for (const index of [0, 1]) {
    const surface = controlSurface(AIRCRAFT, index);
    assert.ok(surface !== undefined);
    near(volume(surface), (behind + nose) * chordSquared * 0.6, 0.02 * nose * chordSquared);
  }
  assert.equal(controlSurface(AIRCRAFT, 2), undefined);
});

void test('a point of a section is where its two directions take it', () => {
  const twisted: WingSection = { leadingEdge: [1, 2, 3], aft: [-2, 0, 1], up: [-1, 0, -2] };
  assert.deepEqual(sectionPlace(twisted, [0.5, 0.25]), [-0.25, 2, 3]);
});

void test('a fuselage is closed, faces outward, and is round without a seam', () => {
  const [body] = AIRCRAFT.fuselages;
  assert.ok(body !== undefined);
  const geometry = fuselageGeometry(body);
  // A polygon of 32 sides in place of each ellipse.
  const area = 16 * Math.sin((2 * Math.PI) / 32) * 0.05 * 0.03;
  near(volume(geometry), area * 0.6, 1e-9);
  const normal = geometry.getAttribute('normal');
  for (const place of [0, 32]) {
    // The underside, where the ring of points begins and ends.
    near(new Vector3().fromBufferAttribute(normal, place).distanceTo(new Vector3(0, -1, 0)), 0);
  }
});

/** How far along the screen's z, which is aft, the motor alone reaches with the propeller at `hub`. */
function motorReach(hub: NedVector, frameMaterial: FrameMaterial): readonly [number, number] {
  const propellers = AIRCRAFT.propellers.map((propeller) => ({
    ...propeller,
    rotors: propeller.rotors.map((rotor) => ({ ...rotor, hub })),
  }));
  // It keeps its wings, for it to be an aircraft with wings, but they have nothing on them.
  const wings = AIRCRAFT.wings.map((wing) => ({ ...wing, strips: [] }));
  const bare = { ...AIRCRAFT, frameMaterial, propellers, wings, fuselages: [] };
  const motor = frameGeometries(bare, GRAY_FINISHES).get('fittings');
  assert.ok(motor !== undefined);
  const along = corners(motor).map(({ z }) => z);
  return [Math.min(...along), Math.max(...along)];
}

void test('an aircraft with wings has no arms, and its motor is on the inner side of its propeller', () => {
  assert.deepEqual([...frameGeometries(AIRCRAFT, GRAY_FINISHES).keys()], ['frame', 'fittings']);
  // The motor is 5 cm long, and its shaft reaches through the propeller.
  for (const material of ['foam', 'composite'] as const) {
    const [front, back] = motorReach([-0.4, 0, 0], material);
    assert.ok(front < 0.351 && front > 0.33, `${material}: ${String(front)}`);
    assert.ok(back >= 0.4 - 1e-6 && back < 0.43, `${material}: ${String(back)}`);
    const [pulling, inside] = motorReach([0.4, 0, 0], material);
    near(pulling, -back, 1e-6);
    near(inside, -front, 1e-6);
  }
});

void test('its span is over its wings, and it takes few draw calls', () => {
  near(spanM(AIRCRAFT), 2 * Math.hypot(0.2, 1), 1e-12);
  assert.ok(hasWings(AIRCRAFT) && !hasWings({ ...AIRCRAFT, wings: [] }));
  let drawn = 0;
  buildAirframe(AIRCRAFT, GRAY).group.traverse((part) => {
    drawn += part instanceof Mesh ? 1 : 0;
  });
  assert.ok(drawn <= DRAW_CALL_BUDGET, String(drawn));
});

void test('a control surface turns about its hinge by its own angle, trailing edge down', () => {
  const [left, right] = [10 * DEG, -15 * DEG];
  for (const [name, side, angle] of [
    ['left', -1, left],
    ['right', 1, right],
  ] as const) {
    // The trailing edge is 0.15 m behind the hinge.
    const edge: readonly [number, number, number] = [
      -0.15 - 0.15 * Math.cos(angle),
      side,
      0.15 * Math.sin(angle),
    ];
    const tip = new Vector3(...toRenderPosition(edge));
    const places = deflected(name, [left, right]);
    const nearest = Math.min(...places.map((corner) => corner.distanceTo(tip)));
    near(nearest, 0);
  }
});

void test("the overlay's line ends on the trailing edge that is drawn", () => {
  const angles = [-0.3, 0.2];
  for (const surface of AIRCRAFT.surfaces) {
    const line = surfaceLine(AIRCRAFT, surface);
    assert.ok(line !== undefined);
    near(line.chordM, 0.15, 1e-12);
    const { start, chordM, toward } = line;
    const [x, y, z] = toward(angles[surface.index] ?? 0);
    near(Math.hypot(x, y, z), 1, 1e-12);
    const end = [start[0] + chordM * x, start[1] + chordM * y, start[2] + chordM * z] as const;
    const ends = deflected(surface.name, angles)
      .toSorted((one, other) => other.z - one.z)
      .slice(0, 2);
    // Half way between the two ends of the edge.
    const place = new Vector3(...toRenderPosition(end));
    const edge = ends.map((corner) => corner.clone().setX(place.x));
    for (const corner of edge) {
      near(corner.distanceTo(place), 0);
    }
  }
  const stranger = {
    index: 7,
    name: 'none',
    hinge: [0, 0, 0],
    axis: [0, 1, 0],
    ...limits,
  } as const;
  assert.equal(surfaceLine(AIRCRAFT, stranger), undefined);
});
