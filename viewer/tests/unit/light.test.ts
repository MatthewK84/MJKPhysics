/** Daylight, exposure and shadow distances, against values worked out apart from the code (#35). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { exposure, exposureValue, withShutter } from '../../src/light/camera.ts';
import { CASCADE_ENDS_M, cascadeShares } from '../../src/light/cascades.ts';
import {
  airMass,
  groundIlluminance,
  skyIlluminance,
  sunIlluminance,
} from '../../src/light/daylight.ts';
import { daylightCalled } from '../../src/light/presets.ts';
import { fitSky, fitted, horizonColor, luminance, sunColor } from '../../src/light/sky-model.ts';
import type { RenderVector } from '../../src/frames.ts';

const PRESETS = ['noon', 'afternoon', 'evening'] as const;

function near(actual: number, expected: number, within: number): void {
  assert.ok(Math.abs(actual - expected) <= within, `${String(actual)} is not ${String(expected)}`);
}

function sunAt(altitudeDeg: number): RenderVector {
  const angle = (altitudeDeg * Math.PI) / 180;
  return [Math.cos(angle), Math.sin(angle), 0];
}

void test('air mass is 1 overhead, 2 at 30 degrees, and grows less than 1 / sine lower down', () => {
  near(airMass(90), 1, 0.001);
  near(airMass(30), 2, 0.01);
  near(airMass(10), 5.586, 0.001);
  assert.ok(airMass(5) < 1 / Math.sin((5 * Math.PI) / 180));
});

void test('daylight is what the formulas give by hand, and brightens with the sun', () => {
  // 133.8 exp(-2.5 / (9.9 + 0.043)) with an air mass of 1.
  near(sunIlluminance(90), 104.06, 0.05);
  near(skyIlluminance(90), 20.07, 0.001);
  near(skyIlluminance(30), 10.035, 0.001);
  near(groundIlluminance(90), 124.1, 0.1);
  const heights = [1, 5, 10, 20, 40, 60, 80, 90];
  const light = heights.map(groundIlluminance);
  assert.deepEqual(
    light,
    [...light].sort((a, b) => a - b),
  );
});

void test('a sun at or below the horizon is refused', () => {
  for (const altitude of [0, -10, 91, Number.NaN]) {
    assert.throws(() => sunIlluminance(altitude), RangeError);
    assert.throws(() => skyIlluminance(altitude), RangeError);
  }
});

void test('exposure follows the camera: one stop less light is half the brightness', () => {
  near(exposureValue({ aperture: 1, shutterS: 1, iso: 100 }), 0, 1e-12);
  near(exposureValue({ aperture: 16, shutterS: 1 / 128, iso: 100 }), 15, 1e-12);
  const wide = { aperture: 8, shutterS: 1 / 100, iso: 100 };
  near(exposure({ ...wide, iso: 200 }) / exposure(wide), 2, 1e-12);
  near(exposure(wide) / exposure({ ...wide, shutterS: 1 / 200 }), 2, 1e-12);
  near(exposure({ aperture: 1, shutterS: 1, iso: 100 }), 1000 / 1.2, 1e-9);
  assert.throws(() => exposure({ ...wide, shutterS: 0 }), RangeError);
  const short = withShutter(wide, 1 / 2000);
  assert.equal(short.shutterS, 1 / 2000);
  near(exposure(short) / exposure(wide), 1, 1e-12);
});

void test('each time of day exposes a gray card as a gray', () => {
  for (const name of PRESETS) {
    const { altitudeDeg, camera } = daylightCalled(name);
    const card = ((0.18 * groundIlluminance(altitudeDeg)) / Math.PI) * exposure(camera);
    assert.ok(card > 0.1 && card < 0.25, `${name}: ${String(card)}`);
  }
  assert.throws(() => daylightCalled('midnight'), /noon, afternoon, evening/);
});

void test('the sky is fitted to the light asked for, and its color only ever weakened', () => {
  for (const name of PRESETS) {
    const { altitudeDeg } = daylightCalled(name);
    const sun = sunAt(altitudeDeg);
    const one = fitSky(sun, 1);
    const ten = fitSky(sun, 10);
    near(ten.scale / one.scale, 10, 1e-9);
    assert.ok(one.colorfulness > 0 && one.colorfulness <= 1);
    const [gray, full] = [horizonColor(sun, { ...one, colorfulness: 0 }), horizonColor(sun, one)];
    near(gray[0], gray[2], 1e-12);
    near(luminance(gray), luminance(full), 1e-12);
  }
  assert.deepEqual(fitted([1, 1, 1], { scale: 3, colorfulness: 0.5 }), [3, 3, 3]);
});

void test('sunlight has luminance 1 at any height and is redder when low', () => {
  const [high, low] = [sunColor(sunAt(60)), sunColor(sunAt(10))];
  near(luminance(high), 1, 1e-12);
  near(luminance(low), 1, 1e-12);
  assert.ok(low[0] / low[2] > 2 * (high[0] / high[2]));
});

void test('the shadow maps end one after another, at the farthest shadow', () => {
  const shares = cascadeShares(Math.max(...CASCADE_ENDS_M));
  assert.deepEqual(shares, [8 / 300, 40 / 300, 1]);
  assert.deepEqual(cascadeShares(20), [0.4, 1, 1]);
});
