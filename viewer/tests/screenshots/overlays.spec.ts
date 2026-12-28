/** The debug overlays, for the book's page about them (#41). */
import { fileURLToPath } from 'node:url';

import { test } from '@playwright/test';

import { drawn, settled } from '../settled.ts';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

/** All but those of the engineering view, which have pictures of their own. */
const OLDER = 'body,world,thrust,drag,force,moment,velocity,surfaces,centers,trails';

test('picture of the overlays', async ({ page }) => {
  const flight = `scenario=square&at=21.2&camera=orbit&overlays=${OLDER}`;
  await page.goto(`?${flight}&graphics=webgl2&instruments=off`);
  await settled(page);
  await page.locator('#scene').screenshot({ path: `${PICTURES}overlays-all.png` });
});

/** The engineering view (#68), from as near as the orbiting camera goes. */
const LOADS = {
  hover: 'scenario=x500-hover&at=8.9&overlays=disks,flow',
  wing: 'scenario=fixed-wing/x8-rectangle&at=33.7&overlays=disks,flow,lift,tufts',
} as const;

for (const [name, query] of Object.entries(LOADS)) {
  test(`picture of the loads: ${name}`, async ({ page }) => {
    await page.goto(`?${query}&camera=orbit&instruments=off&graphics=webgl2`);
    await settled(page);
    await page.locator('#scene').hover();
    await page.mouse.wheel(0, -2000);
    await drawn(page);
    await page.locator('#scene').screenshot({ path: `${PICTURES}loads-${name}.png` });
  });
}
