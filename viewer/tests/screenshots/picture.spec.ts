/** The effects around an aircraft on the ground, for the book's page The picture (#66). */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));
/** Pictures over which edges and shade settle. */
const SETTLED = 40;

test.use({ deviceScaleFactor: 2 });

test('picture of the X500 on the ground', async ({ page }) => {
  await page.goto(
    '?scenario=x500-landing&at=15&camera=orbit&quality=high&instruments=off&graphics=webgl2',
  );
  await expect(page.locator('#status')).toHaveText('Paused', { timeout: 60_000 });
  await page.locator('#scene').hover();
  await page.mouse.wheel(0, -2000);
  await page.evaluate(async (pictures) => {
    for (let picture = 0; picture < pictures; picture += 1) {
      await new Promise(requestAnimationFrame);
    }
  }, SETTLED);
  await page.locator('#scene').screenshot({ path: `${PICTURES}picture-high.png` });
});
