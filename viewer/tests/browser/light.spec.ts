/**
 * The light and the shadows as drawn, measured in the picture by bench/ (#35).
 *
 * The sky's shader belongs to three.js and `sky-model.ts` repeats it, so the card also shows
 * whether a new version of three.js still draws the sky that the viewer expects.
 */
import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { skyIlluminance, sunIlluminance } from '../../src/light/daylight.ts';
import { daylightCalled } from '../../src/light/presets.ts';
import { ARM_M, ROTOR_RADIUS_M } from '../../src/vehicle.ts';
import type { CardLight, ShadowView } from './bench/results.ts';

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
  const north = 2 / Math.tan((daylightCalled('noon').altitudeDeg * Math.PI) / 180);
  // Sunlight is parallel, so level disks cast shadows on level ground at their own size.
  const scale = 0.092 / (2 * Math.SQRT2 * ARM_M);
  const widthM = 2 * scale * (ARM_M + ROTOR_RADIUS_M);
  expect(views).toHaveLength(8);
  for (const view of views) {
    expect(view.darkest).toBeLessThan(0.3);
    expect(Math.abs(view.north - north)).toBeLessThan(0.005);
    expect(Math.abs(view.east)).toBeLessThan(0.005);
    expect(Math.abs(view.widthM - widthM)).toBeLessThan(0.01);
  }
  expect(spread(views.map((view) => view.north))).toBeLessThan(0.001);
  expect(spread(views.map((view) => view.east))).toBeLessThan(0.001);
});
