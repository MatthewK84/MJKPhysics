/** The debug overlays, for the book's page about them (#41). */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

test('picture of the overlays', async ({ page }) => {
  const flight = 'scenario=square&at=21.2&camera=orbit&overlays=all';
  await page.goto(`?${flight}&graphics=webgl2&instruments=off`);
  await expect(page.locator('#status')).toHaveText('Paused', { timeout: 60_000 });
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/, { timeout: 60_000 });
  await page.locator('#scene').screenshot({ path: `${PICTURES}overlays-all.png` });
});
