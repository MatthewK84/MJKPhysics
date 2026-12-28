/** WebGPU and WebGL2 draw the same picture, and the time of each part of one is measured (#71). */
import { chromium, expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import type { GraphicsPicture } from './bench/results.ts';
import { measured } from './measured.ts';

/**
 * WebGPU without a graphics card: Chromium draws with its own software Vulkan. The last switch puts the
 * canvas there too. With `vulkan` in its place Chromium looks for a window system, and on a machine
 * without one, such as CI's, it takes the graphics away at the first picture.
 */
const WEBGPU = [
  '--enable-unsafe-webgpu',
  '--use-webgpu-adapter=swiftshader',
  '--enable-features=Vulkan',
  '--use-vulkan=swiftshader',
  '--use-angle=swiftshader',
];

/** Does `work` on a page of a browser that has WebGPU. */
async function withWebGpu<T>(baseURL: string, work: (page: Page) => Promise<T>): Promise<T> {
  const browser = await chromium.launch({ args: WEBGPU });
  try {
    return await work(await browser.newPage({ baseURL }));
  } finally {
    await browser.close();
  }
}

test('WebGPU draws the picture that WebGL2 does', async ({ page, baseURL }) => {
  const query = (graphics: string): string => `graphics=${graphics}`;
  const [gpu, gl] = await Promise.all([
    withWebGpu(baseURL ?? '', async (other) => measured(other, query('webgpu'), 'graphics')),
    measured(page, query('webgl2'), 'graphics'),
  ]);
  const [one, other] = [gpu, gl] as [GraphicsPicture, GraphicsPicture];
  expect([one.graphics, other.graphics]).toEqual(['WebGPU', 'WebGL2']);
  // A picture of one color would agree with anything: from shaded parts to the sunlit concrete.
  expect(Math.max(...other.light) / Math.min(...other.light)).toBeGreaterThan(4);
  expect(one.light).toHaveLength(other.light.length);
  for (const [square, light] of one.light.entries()) {
    // The two smooth the edges of thin parts from other samples, which is up to 4% of a square.
    expect(light / (other.light[square] ?? 0), `square ${String(square)}`).toBeCloseTo(1, 0.8);
  }
});

test('the viewer flies with WebGPU, and tells what each part of a picture takes', async ({
  baseURL,
}) => {
  await withWebGpu(baseURL ?? '', async (page) => {
    await page.goto('?scenario=x500-hover&quality=low&timing=on&size=320x180&instruments=off');
    await expect(page.locator('#graphics')).toHaveText('WebGPU');
    await expect(page.locator('#status')).toHaveText('Flying');
    await expect(page.locator('#timing-size')).toHaveText('320 × 180');
    const rows = page.locator('#timing-rows');
    for (const part of ['Scene', 'Shadows', 'Graphics card', 'Processor']) {
      await expect(rows.getByRole('row', { name: part })).toHaveText(/\d+\.\d\d$/);
    }
  });
});

test('another quality opens the same flight again', async ({ page }) => {
  await page.goto('?scenario=hover&graphics=webgl2');
  await expect(page.locator('#quality')).toHaveValue('high');
  await page.getByRole('button', { name: 'Picture' }).click();
  await page.locator('#quality').selectOption('low');
  await expect(page).toHaveURL(/scenario=hover&graphics=webgl2&quality=low$/);
  await expect(page.locator('#quality')).toHaveValue('low');
  await expect(page.locator('#status')).toHaveText('Flying');
});

test('the benchmark lists what a step takes', async ({ page }) => {
  await page.goto('benchmark.html?graphics=webgl2');
  await page.getByRole('button', { name: 'Run the benchmark' }).click();
  const [first] = [page.locator('tbody tr').first()];
  await expect(first).toContainText('Quadrotor, chase', { timeout: 100_000 });
  await expect(first.locator('td').nth(2)).toHaveText(/^\d+$/);
});
