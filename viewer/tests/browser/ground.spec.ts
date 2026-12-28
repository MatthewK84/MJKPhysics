/** The photos of the ground change its pattern, not how light it is, and the page can do without them (#62). */
import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { settled } from '../settled.ts';

const STILL =
  '?scenario=x500-hover&at=8&camera=fpv&graphics=webgl2&quality=medium&instruments=off&light=noon';

/** What part of a picture shows: its mean red, green and blue, and how much neighbors differ. */
interface Look {
  readonly mean: readonly number[];
  readonly grain: number;
}

/** The look of the lower part of the scene, which is ground. */
async function groundLook(page: Page): Promise<Look> {
  const png = (await page.locator('#scene').screenshot()).toString('base64');
  return page.evaluate(async (data) => {
    const picture = new Image();
    picture.src = `data:image/png;base64,${data}`;
    await picture.decode();
    const [width, height] = [picture.width, Math.floor(picture.height / 4)];
    const context = new OffscreenCanvas(width, height).getContext('2d');
    if (context === null) {
      throw new Error('no canvas');
    }
    context.drawImage(picture, 0, height - picture.height);
    const points = context.getImageData(0, 0, width, height).data;
    const channel = (own: number): readonly number[] => [
      ...points.filter((_, index) => index % 4 === own),
    ];
    const average = (values: readonly number[]): number =>
      values.reduce((sum, value) => sum + value, 0) / values.length;
    const green = channel(1);
    return {
      mean: [0, 1, 2].map((own) => average(channel(own))),
      grain: average(
        green.slice(1).map((value, index) => Math.abs(value - (green[index] ?? value))),
      ),
    };
  }, png);
}

test('the photos give the ground its grain, and leave its color', async ({ page }) => {
  // Two pages, in a quality that takes a while without a graphics card.
  test.setTimeout(240_000);
  await page.route(/(webp|jpg)$/, (route) => route.abort());
  await page.goto(STILL);
  const graphics = page.locator('#graphics');
  await expect(graphics).toHaveAttribute('data-detail', 'missing');
  await expect(graphics).toHaveText('WebGL2, plain ground');
  await expect(graphics).toHaveAttribute('title', /^Some of the ground did not load: /);
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
  const plain = await groundLook(page);

  await page.unroute(/(webp|jpg)$/);
  await page.goto(STILL);
  await settled(page);
  await expect(graphics).toHaveText('WebGL2');
  const photographed = await groundLook(page);

  test
    .info()
    .annotations.push({ type: 'look', description: JSON.stringify({ plain, photographed }) });
  expect(photographed.grain).toBeGreaterThan(1.3 * plain.grain);
  for (const [index, value] of photographed.mean.entries()) {
    expect(Math.abs(value - (plain.mean[index] ?? Number.NaN))).toBeLessThan(4);
  }
});
