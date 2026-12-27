/** The two real airframes with sharp blades, for the book's Airframe shapes page (#36). */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));
/** The middle of the page, where the vehicle is. At two points a pixel it is 800 points wide. */
const MIDDLE = { x: 200, y: 160, width: 400, height: 250 };

test.use({ deviceScaleFactor: 2 });

for (const [scenario, name] of [
  ['x500-hover', 'x500'],
  ['crazyflie-hover', 'crazyflie'],
] as const) {
  test(`picture of the ${name}`, async ({ page }) => {
    await page.goto(`?scenario=${scenario}&at=2.5&shutter=8000&instruments=off&graphics=webgl2`);
    await expect(page.locator('#status')).toHaveText('Paused', { timeout: 60_000 });
    await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/, { timeout: 60_000 });
    await page.screenshot({ path: `${PICTURES}airframe-${name}.png`, clip: MIDDLE });
  });
}
