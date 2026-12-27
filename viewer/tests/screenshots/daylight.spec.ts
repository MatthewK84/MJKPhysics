/** The same moment of the same flight at three times of day, for the book's Daylight page. */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';

// The size leaves 800 by 450 points to the scene, below and above the page's bars.
test.use({ viewport: { width: 800, height: 574 } });

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

for (const light of ['noon', 'afternoon', 'evening']) {
  test(`picture of ${light}`, async ({ page }) => {
    // WebGL2 on every computer, so that a repeat differs as little as possible.
    await page.goto(`?scenario=square&at=2.5&light=${light}&graphics=webgl2&instruments=off`);
    await expect(page.locator('#status')).toHaveText('Paused', { timeout: 60_000 });
    // The frame rate shows after a second of frames, when everything has been drawn.
    await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/, { timeout: 60_000 });
    await page.locator('#scene').screenshot({ path: `${PICTURES}daylight-${light}.png` });
  });
}
