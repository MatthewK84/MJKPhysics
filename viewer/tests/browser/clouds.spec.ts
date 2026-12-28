/** Clouds as numbers: how many, how bright, where their shadows are, and how the wind carries them (#65). */
import { expect, test } from '@playwright/test';

import type { CloudView } from './bench/results.ts';
import { measured } from './measured.ts';
import { withWebGpu } from './webgpu.ts';

/** What weather reports mean by the names, in shares of the sky: 1 to 2, 3 to 4 and 5 to 7 eighths. */
const EIGHTHS: Readonly<Record<string, readonly [number, number]>> = {
  none: [0, 0],
  few: [1, 2],
  scattered: [3, 4],
  broken: [5, 7],
};

function expectClouds(view: CloudView): void {
  let brighter = Number.POSITIVE_INFINITY;
  expect(view.covers.map(({ name }) => name)).toEqual(Object.keys(EIGHTHS));
  for (const { name, covered, sunlight } of view.covers) {
    const [least, most] = EIGHTHS[name] ?? [Number.NaN, Number.NaN];
    expect(8 * covered, name).toBeGreaterThanOrEqual(least);
    expect(8 * covered, name).toBeLessThanOrEqual(most);
    expect(sunlight, name).toBeLessThan(brighter);
    brighter = sunlight;
  }
  // A shadow lies where a cloud is before the sun.
  expect(view.shadowsAgree).toBeGreaterThan(0.99);
  // Thick clouds have dark bottoms and bright rims, and none is brighter than a sheet in the sun.
  const [dark, , bright] = view.brightness;
  expect(dark).toBeGreaterThan(0.1);
  expect(dark).toBeLessThan(0.3);
  expect(bright).toBeGreaterThan(0.5);
  expect(bright).toBeLessThan(1);
  // The wind carries them whole.
  expect(view.carried).toBeLessThan(0.001);
  expect(view.cleared).toBe(1);
  // Each level is nearer to a picture with very many steps than the one before.
  expect(view.quick.map(({ tier }) => tier)).toEqual(['medium', 'high', 'ultra']);
  let farther = 0.04;
  for (const { tier, left, light } of view.quick) {
    expect(left, tier).toBeLessThan(farther);
    expect(light, tier).toBeLessThan(0.1);
    farther = left;
  }
}

test('clouds cover, shade and move as they should, and are quick to draw well', async ({
  page,
}) => {
  expectClouds((await measured(page, 'graphics=webgl2', 'clouds')) as CloudView);
});

test('and they do with WebGPU', async ({ baseURL }) => {
  await withWebGpu(baseURL ?? '', async (page) => {
    expectClouds((await measured(page, 'graphics=webgpu', 'clouds')) as CloudView);
  });
});
