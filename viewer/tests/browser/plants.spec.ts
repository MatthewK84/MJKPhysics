/** The air that moves the plants, and grass in a gust, as the graphics card has them (#63). */
import { expect, test } from '@playwright/test';

import type { PlantView } from './bench/results.ts';
import { measured } from './measured.ts';

test('grass bends when and where the gust is', async ({ page }) => {
  const query = 'graphics=webgl2&quality=medium';
  const view = (await measured(page, query, 'plants')) as PlantView;
  expect(view.fastestMS).toBeGreaterThan(9);
  expect(Math.max(...view.airErrorsMS)).toBeLessThan(0.002);
  // At 2 m/s the gust is 6 m upwind 3 s sooner than at the aircraft, and 6 m downwind 3 s later.
  expect(view.gust.map(({ beyondM }) => beyondM)).toEqual([-6, 0, 6]);
  for (const { beyondM, middleS, beforeM, lowestM } of view.gust) {
    expect(Math.abs(middleS - (12 + beyondM / 2)), `${String(beyondM)} m`).toBeLessThan(0.25);
    expect(lowestM).toBeLessThan(0.93 * beforeM);
  }
});
