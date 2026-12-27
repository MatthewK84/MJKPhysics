/** Daylight, exposure and shadow distances, against values worked out apart from the code (#35). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { exposure, exposureValue, withShutter } from '../../src/light/camera.ts';
import { cascadeShares } from '../../src/light/cascades.ts';
import { daylightCalled } from '../../src/light/presets.ts';
import { Air, ClearSky } from '../../src/sky/clear-sky.ts';
import { luminance } from '../../src/sky/color.ts';

const PRESETS = ['noon', 'afternoon', 'evening'] as const;

function near(actual: number, expected: number, within: number): void {
  assert.ok(Math.abs(actual - expected) <= within, `${String(actual)} is not ${String(expected)}`);
}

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
  const air = new Air();
  for (const name of PRESETS) {
    const { altitudeDeg, camera } = daylightCalled(name);
    const { groundKlx } = new ClearSky(air, altitudeDeg);
    const card = ((0.18 * luminance(groundKlx)) / Math.PI) * exposure(camera);
    assert.ok(card > 0.18 && card < 0.32, `${name}: ${String(card)}`);
  }
  assert.throws(() => daylightCalled('midnight'), /noon, afternoon, evening/);
});

void test('the shadow maps end one after another, at the farthest shadow', () => {
  const ends = [8, 40, 300];
  assert.deepEqual(cascadeShares(ends, 300), [8 / 300, 40 / 300, 1]);
  assert.deepEqual(cascadeShares(ends, 20), [0.4, 1, 1]);
});
