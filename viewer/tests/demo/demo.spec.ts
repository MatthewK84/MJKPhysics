/** The published demo: it flies from its folder in the site, and is small enough to start fast (#83). */
import { expect, test } from '@playwright/test';

import { watch } from '../watch.ts';

/** A slow broadband line, in bits a second. */
const LINE = 25e6;
/** How long that line may take, in seconds. That leaves 3 of the 5 seconds for the computer. */
const DOWNLOAD_S = 2;
/** The ground's photos and the hills. The flight starts without them, so they may come before it or after. */
const LATER = /-(?:color|detail)-[^/]+\.(?:webp|jpg)$|\.terrain$/;
/** CI's computers draw without a graphics card, and take their time with the first picture. */
const FIRST_PICTURE = { timeout: 90_000 };

test('the demo flies, from a download that fits its time', async ({ page, baseURL }) => {
  const problems = watch(page, baseURL ?? '');
  const sizes: Promise<number>[] = [];
  page.on('response', (response) => {
    if (!LATER.test(response.url())) {
      sizes.push(response.body().then((body) => body.length));
    }
  });
  await page.goto('demo/');
  await expect(page.locator('#status')).toHaveText('Flying', FIRST_PICTURE);
  await expect(page.locator('#scenario')).toHaveValue('square');
  const bytes = (await Promise.all(sizes)).reduce((sum, size) => sum + size, 0);
  // As it is on the disk: a host that compresses it only makes it faster.
  console.log(`the flight waits for ${(bytes / 1e6).toFixed(2)} MB uncompressed`);
  expect(bytes).toBeGreaterThan(1e6);
  expect((bytes * 8) / LINE).toBeLessThan(DOWNLOAD_S);
  expect(problems).toEqual([]);
});

test('the book leads to the demo', async ({ page }) => {
  await page.goto('viewer.html');
  await page.getByRole('link', { name: 'Open the live demo' }).click();
  await expect(page).toHaveURL(/\/demo\/$/);
  await expect(page.locator('#status')).toHaveText('Flying', FIRST_PICTURE);
});

test('the book leads to the benchmark, which draws', async ({ page }) => {
  await page.goto('quality.html');
  await page.getByRole('link', { name: 'Run the benchmark' }).click();
  await expect(page).toHaveURL(/\/demo\/benchmark\.html$/);
  await page.getByRole('button', { name: 'Run the benchmark' }).click();
  await expect(page.locator('tbody tr').first()).toContainText('Quadrotor, chase', {
    timeout: 100_000,
  });
});
