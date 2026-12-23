/**
 * The light and the shadows as drawn, measured in the picture by bench/ (#35).
 *
 * The sky's shader belongs to three.js and `sky-model.ts` repeats it, so the card also shows
 * whether a new version of three.js still draws the sky that the viewer expects.
 */
import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { DRAW_CALL_BUDGET } from '../../src/airframe/build.ts';
import { CASCADE_ENDS_M } from '../../src/light/cascades.ts';
import { skyIlluminance, sunIlluminance } from '../../src/light/daylight.ts';
import { daylightCalled } from '../../src/light/presets.ts';
import type { AirframeCalls, CardLight, Refusal, ShadowView } from './bench/results.ts';

const BENCH = 'http://localhost:4174/tests/browser/bench/index.html';

async function measured(page: Page, query: string): Promise<unknown> {
  await page.goto(`${BENCH}?${query}`);
  const result = page.locator('#result');
  await expect(result).not.toBeEmpty({ timeout: 60_000 });
  const answer: unknown = JSON.parse((await result.textContent()) ?? '');
  expect(answer).not.toHaveProperty('error');
  return answer;
}

for (const name of ['noon', 'afternoon', 'evening']) {
  test(`a card outdoors gets the light of the formulas: ${name}`, async ({ page }) => {
    const { altitudeDeg } = daylightCalled(name);
    const light = (await measured(page, `measure=card&light=${name}`)) as CardLight;
    const sun = sunIlluminance(altitudeDeg) * Math.sin((altitudeDeg * Math.PI) / 180);
    expect(light.sunKlx / sun).toBeCloseTo(1, 1);
    expect(light.skyKlx / skyIlluminance(altitudeDeg)).toBeCloseTo(1, 1);
  });
}

function spread(values: readonly number[]): number {
  return Math.max(...values) - Math.min(...values);
}

test("a Crazyflie's shadow from 2 m up is visible, steady and in place", async ({ page }) => {
  const views = (await measured(page, 'measure=shadow&light=noon')) as readonly ShadowView[];
  // The board, which casts most of the shadow, is 10 mm below the center of mass.
  const north = (2 - 0.01) / Math.tan((daylightCalled('noon').altitudeDeg * Math.PI) / 180);
  // Sunlight is parallel, so the shadow is as wide as the vehicle: from motor to motor at least,
  // and from tip to tip at most, since the tips are finer than the shadow map can show.
  const [motorsM, tipsM] = [0.072, 0.111];
  expect(views).toHaveLength(8);
  for (const view of views) {
    expect(view.darkest).toBeLessThan(0.3);
    expect(Math.abs(view.north - north)).toBeLessThan(0.005);
    expect(Math.abs(view.east)).toBeLessThan(0.005);
    expect(view.widthM).toBeGreaterThan(motorsM);
    expect(view.widthM).toBeLessThan(tipsM);
  }
  // A point of the picture covers about 2.6 mm there.
  expect(spread(views.map((view) => view.north))).toBeLessThan(0.002);
  expect(spread(views.map((view) => view.east))).toBeLessThan(0.002);
});

test('every airframe keeps to its budget of draw calls', async ({ page }) => {
  const counts = (await measured(page, 'measure=calls&light=noon')) as readonly AirframeCalls[];
  expect(counts).toHaveLength(4);
  // The test model is two parts; the X500's propellers turn two ways.
  expect(counts.at(-1)?.calls).toBe(4);
  for (const { calls, withShadows } of counts) {
    expect(calls).toBeGreaterThan(0);
    expect(calls).toBeLessThanOrEqual(DRAW_CALL_BUDGET);
    expect(withShadows).toBeLessThanOrEqual(DRAW_CALL_BUDGET * (1 + CASCADE_ENDS_M.length));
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
