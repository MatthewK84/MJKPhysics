/** Places on the skin of a fuselage and of a wing: that parts fixed there touch it. */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  heightAt,
  mainFuselage,
  mainStrip,
  onSkin,
  onStrip,
  sectionAt,
  tipStrip,
} from '../../src/airframe/detail/places.ts';
import type {
  AirframeShape,
  CrossSection,
  SectionPoint,
  WingSection,
  WingStrip,
} from '../../src/airframe/shape.ts';

/** Within a picometer. */
function near(actual: number, expected: number): void {
  assert.ok(Math.abs(actual - expected) < 1e-12, `${String(actual)} is not ${String(expected)}`);
}

const POD: readonly CrossSection[] = [
  { center: [1, 0, 0], widthM: 0.1, heightM: 0.2 },
  { center: [0, 0, 0.1], widthM: 0.3, heightM: 0.4 },
  { center: [-1, 0, 0.1], widthM: 0.1, heightM: 0.1 },
];
const BOOM: readonly CrossSection[] = [
  { center: [0, 0.5, 0], widthM: 0.02, heightM: 0.02 },
  { center: [-2, 0.5, 0], widthM: 0.02, heightM: 0.02 },
];

function end(right: number, chordM: number, down = 0): WingSection {
  return { leadingEdge: [0, right, down], aft: [-chordM, 0, 0], up: [0, 0, -chordM] };
}

function strip(inner: WingSection, outer: WingSection): WingStrip {
  return { ends: [inner, outer] };
}

/** A diamond a fifth as thick as its chord. */
const DIAMOND: readonly SectionPoint[] = [
  [1, 0],
  [0.5, 0.1],
  [0, 0],
  [0.5, -0.1],
];
const INNER = strip(end(0, 0.4), end(0.3, 0.4));
const MAIN = strip(end(0.3, 0.4), end(1, 0.3));
const WINGLET = strip(end(1, 0.3), end(1.1, 0.1, -0.3));
const LEFT = strip(end(0, 0.4), end(-1.1, 0.3));

const WINGS: AirframeShape['wings'] = [
  { section: DIAMOND, strips: [LEFT] },
  { section: DIAMOND, strips: [INNER, MAIN] },
  { section: DIAMOND, strips: [WINGLET] },
];

function shaped(wings: AirframeShape['wings']): AirframeShape {
  return {
    frameMaterial: 'foam',
    body: { center: [0, 0, 0], size: [1, 1, 1] },
    armWidthM: 0,
    motorDiameterM: 0.04,
    motorHeightM: 0.04,
    reference: [0, 0, 0],
    massKg: 1,
    propellers: [],
    wings,
    surfaces: [],
    fuselages: [BOOM, POD],
  };
}

void test('a cross-section between two is as far between them as its place', () => {
  const section = sectionAt(POD, 0.25);
  assert.ok(section !== undefined);
  near(section.center[0], 0.5);
  near(section.center[2], 0.05);
  near(section.widthM, 0.2);
  near(section.heightM, 0.3);
  near(sectionAt(POD, 0)?.heightM ?? 0, 0.2);
  near(sectionAt(POD, 1)?.heightM ?? 0, 0.1);
  assert.equal(sectionAt([], 0.5), undefined);
});

void test('a place on the skin is on the ellipse, from the top toward the right', () => {
  const [top, right, bottom] = [0, Math.PI / 2, Math.PI].map((aroundRad) =>
    onSkin(POD, { along: 0.5, aroundRad }),
  );
  assert.ok(top !== undefined && right !== undefined && bottom !== undefined);
  near(top[2], 0.1 - 0.2);
  near(right[1], 0.15);
  near(right[2], 0.1);
  near(bottom[2], 0.1 + 0.2);
  near(onSkin(POD, { along: 0.5, aroundRad: 0 }, 0.01)[2], top[2] - 0.01);
});

void test('the pod is the main fuselage, not a boom', () => {
  assert.equal(mainFuselage(shaped([])), POD);
  assert.equal(mainFuselage({ ...shaped([]), fuselages: [] }), undefined);
});

void test('the lamps are at the tips, and the airspeed tube is on the wing and not on its winglet', () => {
  const shape = shaped(WINGS);
  assert.equal(tipStrip(shape, 1), WINGLET);
  assert.equal(tipStrip(shape, -1), LEFT);
  assert.equal(mainStrip(shape), MAIN);
  assert.equal(mainStrip(shaped([])), undefined);
  assert.equal(tipStrip(shaped([]), 1), undefined);
});

void test("a section's height is read between its points, above and below", () => {
  near(heightAt(DIAMOND, 0.25, true), 0.05);
  near(heightAt(DIAMOND, 0.75, true), 0.05);
  near(heightAt(DIAMOND, 0.25, false), -0.05);
  assert.equal(heightAt(DIAMOND, 1.5, true), 0);
  const [forward, right, down] = onStrip(MAIN, 0.5, [0.5, 0.1]);
  near(forward, -0.175);
  near(right, 0.65);
  near(down, -0.035);
});
