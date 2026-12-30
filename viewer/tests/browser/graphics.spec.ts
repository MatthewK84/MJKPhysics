/** WebGPU and WebGL2 draw the same picture, and the time of each part of one is measured (#71). */
import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import type { GraphicsPicture } from './bench/results.ts';
import { measured } from './measured.ts';
import { withWebGpu } from './webgpu.ts';

/** How each graphics interface draws a vehicle outdoors in this light, and how far apart the two are. */
async function expectAlike(page: Page, baseURL: string, light: string): Promise<void> {
  const query = (graphics: string): string => `graphics=${graphics}&light=${light}`;
  const [gpu, gl] = await Promise.all([
    withWebGpu(baseURL, async (other) => measured(other, query('webgpu'), 'graphics')),
    measured(page, query('webgl2'), 'graphics'),
  ]);
  const [one, other] = [gpu, gl] as [GraphicsPicture, GraphicsPicture];
  expect([one.graphics, other.graphics]).toEqual(['WebGPU', 'WebGL2']);
  // A picture of one color would agree with anything: from shaded parts to the sunlit concrete.
  expect(Math.max(...other.light) / Math.min(...other.light)).toBeGreaterThan(4);
  expect(one.light).toHaveLength(other.light.length);
  for (const [square, shine] of one.light.entries()) {
    // The two smooth the edges of thin parts from other samples, which is up to 4% of a square.
    expect(shine / (other.light[square] ?? 0), `square ${String(square)}`).toBeCloseTo(1, 0.8);
  }
}

test('WebGPU draws the picture that WebGL2 does', async ({ page, baseURL }) => {
  await expectAlike(page, baseURL ?? '', 'noon');
});

test('and it does in the mist of the evening', async ({ page, baseURL }) => {
  await expectAlike(page, baseURL ?? '', 'evening');
});

test('the viewer flies with WebGPU, and tells what each part of a picture takes', async ({
  baseURL,
}) => {
  await withWebGpu(baseURL ?? '', async (page) => {
    await page.goto('?scenario=x500-hover&quality=low&timing=on&size=320x180&instruments=off');
    await expect(page.locator('#graphics')).toHaveText('WebGPU');
    await expect(page.locator('#status')).toHaveText('Flying');
    await expect(page.locator('#timing-size')).toHaveText('320 × 180');
    await expect(page.locator('#timing-load')).toHaveText(
      /^[1-9]\d+ drawings, 0\.(?!00)\d\d million triangles$/,
    );
    const rows = page.locator('#timing-rows');
    for (const part of ['Scene', 'Shadows', 'Graphics card', 'Processor']) {
      await expect(rows.getByRole('row', { name: part })).toHaveText(/\d+\.\d\d$/);
    }
  });
});

test('another quality opens the same flight again', async ({ page }) => {
  await page.goto('?scenario=hover&graphics=webgl2');
  await expect(page.locator('#quality')).toHaveValue('auto');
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

test('a computer that is too slow draws fewer points, then with a lower level, and remembers it', async ({
  page,
}) => {
  // Without a graphics card, every level but the lowest is too much, and finding out takes a few pictures.
  test.slow();
  const patience = { timeout: 90_000 };
  await page.goto('?scenario=hover&at=1&graphics=webgl2&instruments=off');
  await page.evaluate(() => {
    localStorage.setItem('mjk-quality', `medium ${String(Date.now())}`);
  });
  const canvas = page.locator('#scene');
  await page.goto('?scenario=x500-hover&graphics=webgl2&instruments=off&points=all');
  await expect(page.locator('#quality option:checked')).toHaveText('Automatic: medium');
  await expect(page.locator('#status')).toHaveText('Flying');
  const whole = await canvas.evaluate((drawn: HTMLCanvasElement) => drawn.width);

  await page.goto('?scenario=x500-hover&graphics=webgl2&instruments=off');
  await expect(page.locator('#status')).toHaveText('Flying');
  await expect
    .poll(() => canvas.evaluate((drawn: HTMLCanvasElement) => drawn.width), patience)
    .toBeLessThan(0.7 * whole);
  await expect(page.locator('#quality option:checked')).toHaveText('Automatic: low', patience);
  // The flight begins again, and is the same.
  await expect(page.locator('#status')).toHaveText('Flying');
  await page.getByRole('button', { name: 'Pause' }).click();
  await expect.poll(() => canvas.evaluate((drawn: HTMLCanvasElement) => drawn.width)).toBe(whole);
});
