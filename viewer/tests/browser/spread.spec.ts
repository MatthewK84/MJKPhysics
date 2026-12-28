/** What moves or is out of focus lands where the shutter and the lens put it (#66). */
import { expect, test } from '@playwright/test';

import type { SpreadSeen } from './bench/results.ts';
import { measured } from './measured.ts';
import { withWebGpu } from './webgpu.ts';

function expectSpread({ motion, leaked, focus, sharp }: SpreadSeen): void {
  expect(focus).not.toHaveLength(0);
  // A line that moves by 12 points while the shutter is open is as light everywhere as it should be.
  expect(motion.off).toBeLessThan(0.05);
  expect(motion.total).toBeGreaterThan(0.97);
  expect(motion.total).toBeLessThan(1.03);
  // What moves behind something still does not shine through it.
  expect(leaked).toBeLessThan(0.001);

  for (const { awayM, radius, expected, total } of focus) {
    // Less than a point of the picture can't be told apart from the size of the points.
    expect(Math.abs(radius - expected), `${String(awayM)} m`).toBeLessThan(1);
    expect(Math.abs(total - 1), `${String(awayM)} m`).toBeLessThan(0.02);
  }
  expect(sharp).toBeLessThan(0.001);
}

test('motion and focus spread light as far as they should, and lose none', async ({ page }) => {
  expectSpread((await measured(page, 'graphics=webgl2', 'spread')) as SpreadSeen);
});

test('and they do with WebGPU', async ({ baseURL }) => {
  await withWebGpu(baseURL ?? '', async (page) => {
    expectSpread((await measured(page, 'graphics=webgpu', 'spread')) as SpreadSeen);
  });
});
