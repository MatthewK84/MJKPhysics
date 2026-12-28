/** What the air along the ground raises, and where it goes (#67). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import {
  EVERY_S,
  LASTS_S,
  MOST_RINGS,
  dustRate,
  outM,
  raisedKgS,
  raises,
  ringEnd,
  ringsAt,
  sprayRate,
} from '../../src/downwash/raised.ts';
import { NO_WASH, inducedMS, washOf, washSpeed } from '../../src/downwash/wash.ts';
import type { Wash } from '../../src/downwash/wash.ts';
import { besideM } from '../../src/ground/marks.ts';

const X500 = { pushN: 19.6, areaM2: 0.2027 };
const CRAZYFLIE = { pushN: 0.27, areaM2: 0.00694 };

function near(found: number, expected: number, within: number): void {
  assert.ok(Math.abs(found - expected) <= within, `${String(found)}, not ${String(expected)}`);
}

/** Rotors that hover `radii` of all their disks up. */
function hovering({ pushN, areaM2 }: typeof X500, radii: number): Wash {
  const heightM = radii * Math.sqrt(areaM2 / Math.PI);
  return washOf({ at: [0, 0], heightM, pushN, areaM2, pastMS: [0, 0] });
}

void test('slow air raises nothing, and faster air more than its speed asks for', () => {
  assert.equal(dustRate(3.1), 0);
  assert.ok(dustRate(3.2) > 0);
  // Far above the threshold it goes with the third power of the speed.
  near(dustRate(4000) / dustRate(2000), 8, 0.02);
  assert.equal(sprayRate(6.6), 0);
  near(sprayRate(2 * 6.6), 3 * 3e-3 * 1.225 * 6.6, 1e-12);
});

void test('water breaks up from the speed that Kelvin and Helmholtz found', () => {
  const [tension, gravity, water, air] = [0.0728, 9.81, 998, 1.225];
  near(Math.sqrt((2 * Math.sqrt(tension * gravity * water)) / air), 6.6, 0.1);
});

void test('a ring ends where the air is too slow, and what is slow has none', () => {
  const wash = hovering(X500, 3);
  assert.equal(dustRate(washSpeed(wash, 1.001 * ringEnd(wash) * wash.peakM)), 0);
  assert.ok(dustRate(washSpeed(wash, 0.999 * ringEnd(wash) * wash.peakM)) > 0);
  assert.ok(raises(wash));
  assert.ok(!raises(NO_WASH));
  assert.ok(!raises(hovering(X500, 40)));
});

void test('what is raised goes out as fast as the air does there', () => {
  const wash = hovering(X500, 3);
  const [from, share] = [1.2 * wash.peakM, 0.6];
  assert.equal(outM(wash, from, share, 0), from);
  for (const ageS of [0.1, 1, 3]) {
    const [before, after] = [-1e-4, 1e-4].map((step) => outM(wash, from, share, ageS + step));
    const speed = ((after ?? 0) - (before ?? 0)) / 2e-4;
    near(speed, share * washSpeed(wash, outM(wash, from, share, ageS)), 1e-5);
  }
});

void test('as many radii up, the more a rotor presses on its disk, the more it raises', () => {
  const pressed = ({ pushN, areaM2 }: typeof X500): number => inducedMS(pushN, areaM2);
  assert.ok(pressed(X500) > 1.5 * pressed(CRAZYFLIE));
  const over = (rotors: typeof X500, rate: typeof dustRate): number =>
    raisedKgS(hovering(rotors, 3), rate) / rotors.areaM2;
  assert.ok(over(X500, dustRate) > 4 * over(CRAZYFLIE, dustRate));
  assert.ok(over(X500, sprayRate) > 10 * over(CRAZYFLIE, sprayRate));
});

void test('a moment has the same rings however one gets there', () => {
  const wash = hovering(X500, 3);
  const air = (timeS: number): Pick<ReturnType<typeof ringsAt>[number], 'wash' | 'windMS'> => ({
    wash: timeS < 9 ? NO_WASH : wash,
    windMS: [1, 0],
  });
  const rings = ringsAt(10.05, air);
  assert.deepEqual(
    rings.map(({ number }) => number),
    [90, 91, 92, 93, 94, 95, 96, 97, 98, 99, 100],
  );
  near(rings.at(-1)?.ageS ?? Number.NaN, 0.05, 1e-9);
  assert.equal(ringsAt(20, air).length, MOST_RINGS);
  assert.ok((ringsAt(20, air)[0]?.ageS ?? Infinity) <= LASTS_S - EVERY_S + 1e-9);
  assert.equal(ringsAt(0, air).length, 0);
  // Before the first moment that is known there is nothing.
  assert.equal(ringsAt(20, () => undefined).length, 0);
});

void test('nothing stands in the pond', () => {
  assert.equal(besideM(28, -7), 0);
  near(besideM(28, -20), 7, 1e-12);
});
