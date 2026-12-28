/** The pictures of the README. Without a graphics card they take up to a quarter of an hour each. */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';

import { settled } from '../settled.ts';

const PICTURES = fileURLToPath(new URL('../../../assets/readme/', import.meta.url));
/** Pictures over which edges, shade and clouds settle. */
const SETTLED = 40;
/** The X500's rotors take the engine a while, and so do the first pictures. */
const FLOWN = { timeout: 600_000 };

const VIEWS = [
  {
    name: 'x8-foothills',
    query: 'scenario=fixed-wing/x8-foothills&at=62&clouds=scattered&quality=ultra',
    nearer: 0,
  },
  { name: 'x500-low', query: 'scenario=x500-dust&at=18&camera=orbit&quality=high', nearer: 600 },
  {
    name: 'aerosonde-evening',
    query:
      'scenario=fixed-wing/aerosonde-speeds&at=40&light=evening&clouds=few&camera=orbit&quality=ultra',
    nearer: 400,
  },
  {
    name: 'x500-loads',
    query:
      'scenario=x500-hover&at=8&camera=orbit&overlays=disks,flow&light=afternoon&quality=ultra',
    nearer: 400,
  },
] as const;

test.describe.configure({ timeout: 2_400_000 });
test.use({ viewport: { width: 1200, height: 756 } });

for (const { name, query, nearer } of VIEWS) {
  test(`picture of ${name}`, async ({ page }) => {
    await page.goto(`?${query}&instruments=off&graphics=webgl2`);
    await expect(page.locator('#status')).toHaveText('Paused', FLOWN);
    await expect(page.locator('#graphics')).toHaveAttribute('data-detail', 'loaded', FLOWN);
    await settled(page);
    if (nearer > 0) {
      await page.locator('#scene').hover();
      await page.mouse.wheel(0, -nearer);
    }
    await page.evaluate(async (pictures) => {
      for (let picture = 0; picture < pictures; picture += 1) {
        await new Promise(requestAnimationFrame);
      }
    }, SETTLED);
    await page.locator('#scene').screenshot({ path: `${PICTURES}${name}.png` });
  });
}
