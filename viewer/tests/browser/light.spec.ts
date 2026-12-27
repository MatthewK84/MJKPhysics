/**
 * The light and the shadows as drawn, measured in the picture by bench/ (#35).
 *
 * The sky's light is worked out by the page and drawn from a table, so the card also shows whether
 * what is drawn is what was worked out.
 */
import { expect, test } from '@playwright/test';

import { DRAW_CALL_BUDGET } from '../../src/airframe/build.ts';
import { daylightCalled } from '../../src/light/presets.ts';
import { USUAL_TIER, qualityOf } from '../../src/quality/tiers.ts';
import { Air, ClearSky } from '../../src/sky/clear-sky.ts';
import { luminance } from '../../src/sky/color.ts';
import type { AirframeCalls, CardLight, Refusal, ShadowViews } from './bench/results.ts';
import { measured } from './measured.ts';

const SHADOW_MAPS = qualityOf(USUAL_TIER).shadowEndsM.length;

for (const name of ['noon', 'afternoon', 'evening']) {
  test(`a card outdoors gets the light of the sun and the sky: ${name}`, async ({ page }) => {
    const { altitudeDeg } = daylightCalled(name);
    const light = (await measured(page, `measure=card&light=${name}`)) as CardLight;
    const sky = new ClearSky(new Air(), altitudeDeg);
    expect(light.sunKlx / (luminance(sky.sunKlx) * sky.sunUp)).toBeCloseTo(1, 1);
    expect(light.skyKlx / luminance(sky.skyKlx)).toBeCloseTo(1, 1);
  });
}

function spread(values: readonly number[]): number {
  return Math.max(...values) - Math.min(...values);
}

function mean(values: readonly number[]): number {
  return values.reduce((sum, value) => sum + value, 0) / values.length;
}

test("a Crazyflie's shadow from 2 m up is visible, steady and in place", async ({ page }) => {
  const seen = (await measured(page, 'measure=shadow&light=noon')) as ShadowViews;
  const { drifting, slid } = seen;
  // The board, which casts most of the shadow, is 10 mm below the center of mass.
  const north = (2 - 0.01) / Math.tan((daylightCalled('noon').altitudeDeg * Math.PI) / 180);
  // Sunlight is parallel, so the shadow is as wide as the vehicle: from motor to motor at least,
  // and from tip to tip at most, since the tips are finer than the shadow map can show.
  const [motorsM, tipsM] = [0.072, 0.111];
  expect(drifting).toHaveLength(8);
  for (const view of drifting) {
    expect(view.darkest).toBeLessThan(0.3);
    expect(view.widthM).toBeGreaterThan(motorsM);
    expect(view.widthM).toBeLessThan(tipsM);
  }
  // A point of the picture covers about 2.6 mm there.
  expect(spread(drifting.map((view) => view.north))).toBeLessThan(0.002);
  expect(spread(drifting.map((view) => view.east))).toBeLessThan(0.002);
  // The shadow map's points are a centimeter apart, so in one place the shadow is up to 7 mm off, but
  // not on the average of many.
  expect(slid).toHaveLength(24);
  expect(Math.abs(mean(slid.map((view) => view.north)) - north)).toBeLessThan(0.002);
  expect(Math.abs(mean(slid.map((view) => view.east)))).toBeLessThan(0.002);
});

test('every airframe keeps to its budget of draw calls', async ({ page }) => {
  const counts = (await measured(page, 'measure=calls&light=noon')) as readonly AirframeCalls[];
  expect(counts).toHaveLength(4);
  // The test model is two parts; the X500's propellers are hubs, blades each way, and their blur.
  expect(counts.at(-1)?.calls).toBe(6);
  for (const { calls, withShadows } of counts) {
    expect(calls).toBeGreaterThan(0);
    expect(calls).toBeLessThanOrEqual(DRAW_CALL_BUDGET);
    expect(withShadows).toBeLessThanOrEqual(DRAW_CALL_BUDGET * (1 + SHADOW_MAPS));
  }
});

test('a model with a picture outside its file is refused, and nothing is fetched', async ({
  page,
}) => {
  const picture = 'https://example.org/logo.png';
  const fetched: string[] = [];
  page.on('request', (request) => fetched.push(request.url()));
  const query = `measure=outside&picture=${encodeURIComponent(picture)}`;
  const { refused } = (await measured(page, query)) as Refusal;
  expect(refused).toContain(`it needs ${picture}, which is not inside it`);
  expect(fetched).not.toContain(picture);
});
