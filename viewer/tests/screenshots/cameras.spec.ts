/** One moment of a hover as three cameras see it, for the book's Cameras page (#38). */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

for (const camera of ['orbit', 'observer', 'fpv']) {
  test(`picture of ${camera}`, async ({ page }) => {
    await page.goto(`?scenario=x500-hover&at=8&graphics=webgl2&camera=${camera}`);
    await expect(page.locator('#status')).toHaveText('Paused');
    await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/, { timeout: 60_000 });
    await page.locator('#scene').screenshot({ path: `${PICTURES}camera-${camera}.png` });
  });
}
