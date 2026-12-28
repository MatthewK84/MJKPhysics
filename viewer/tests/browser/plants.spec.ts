/** The air that moves the plants, and grass in a gust, as the graphics card has them (#63). */
import { expect, test } from '@playwright/test';

import type { PlantView } from './bench/results.ts';
import { measured } from './measured.ts';
import { withWebGpu } from './webgpu.ts';

function expectPlants(view: PlantView): void {
  expect(view.fastestMS).toBeGreaterThan(9);
  expect(Math.max(...view.airErrorsMS)).toBeLessThan(0.002);
  // At 2 m/s the gust is 6 m upwind 3 s sooner than at the aircraft, and 6 m downwind 3 s later.
  expect(view.gust.map(({ beyondM }) => beyondM)).toEqual([-6, 0, 6]);
  for (const { beyondM, middleS, beforeM, lowestM } of view.gust) {
    expect(Math.abs(middleS - (12 + beyondM / 2)), `${String(beyondM)} m`).toBeLessThan(0.25);
    expect(lowestM).toBeLessThan(0.93 * beforeM);
  }
  // Shrubs and trees beside the aircraft lean at the same time, and their flat pictures as they do.
  expect(view.leaning.map(({ kind }) => kind)).toEqual(['shrub', 'pine']);
  for (const { kind, middleS, whole, flat } of view.leaning) {
    expect(Math.abs(middleS - 12), kind).toBeLessThan(0.25);
    const [calm, calmFlat] = [whole[0] ?? Number.NaN, flat[0] ?? Number.NaN];
    expect(Math.max(...whole) - calm).toBeGreaterThan(0.03);
    const apart = whole.map((own, index) =>
      Math.abs(own - calm - ((flat[index] ?? Number.NaN) - calmFlat)),
    );
    // One leaf more or less among the highest moves the mean of one picture.
    expect(Math.max(...apart), kind).toBeLessThan(0.015);
    expect(apart.reduce((sum, own) => sum + own, 0) / apart.length, kind).toBeLessThan(0.005);
  }
  // Trees grow where the ground is painted as woods.
  const [apart, covered] = view.woods;
  expect(covered).toBeGreaterThan(0.2);
  expect(apart).toBeLessThan(0.04);
}

test('grass, shrubs and trees bend when and where the gust is', async ({ page }) => {
  expectPlants((await measured(page, 'graphics=webgl2&quality=medium', 'plants')) as PlantView);
});

test('and they do with WebGPU', async ({ baseURL }) => {
  await withWebGpu(baseURL ?? '', async (page) => {
    expectPlants((await measured(page, 'graphics=webgpu&quality=medium', 'plants')) as PlantView);
  });
});
