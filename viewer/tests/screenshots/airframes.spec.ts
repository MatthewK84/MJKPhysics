/** The real airframes with sharp blades, for the book's Airframe shapes page (#36). */
import { fileURLToPath } from 'node:url';

import { test } from '@playwright/test';

import { settled } from '../settled.ts';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));
/** The middle of the page, where the vehicle is. At two points a pixel it is 800 points wide. */
const MIDDLE = { x: 200, y: 160, width: 400, height: 250 };

const STILL = 'shutter=8000&instruments=off&graphics=webgl2';

test.use({ deviceScaleFactor: 2 });

for (const [scenario, name] of [
  ['x500-hover', 'x500'],
  ['crazyflie-hover', 'crazyflie'],
] as const) {
  test(`picture of the ${name}`, async ({ page }) => {
    await page.goto(`?scenario=${scenario}&at=2.5&${STILL}`);
    await settled(page);
    await page.screenshot({ path: `${PICTURES}airframe-${name}.png`, clip: MIDDLE });
  });
}

/** Aircraft with wings are too small in the chase camera's picture, so these are from closer by. */
for (const [scenario, name] of [
  ['x8-rectangle', 'x8'],
  ['aerosonde-speeds', 'aerosonde'],
] as const) {
  test(`picture of the ${name}`, async ({ page }) => {
    await page.goto(`?scenario=fixed-wing/${scenario}&at=5&camera=orbit&${STILL}`);
    await settled(page);
    const [x, y] = [MIDDLE.x + MIDDLE.width / 2, MIDDLE.y + MIDDLE.height / 2];
    await page.mouse.move(x, y);
    await page.mouse.wheel(0, -3000);
    await page.mouse.down();
    await page.mouse.move(x - 230, y + 20, { steps: 4 });
    await page.mouse.up();
    await page.evaluate(async () => {
      for (let frame = 0; frame < 8; frame += 1) {
        await new Promise(requestAnimationFrame);
      }
    });
    await page.screenshot({ path: `${PICTURES}airframe-${name}.png`, clip: MIDDLE });
  });
}
