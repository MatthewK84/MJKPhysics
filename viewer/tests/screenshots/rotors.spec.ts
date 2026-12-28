/** One moment of a hover as three cameras see it, for the book's Rotor appearance page (#37). */
import { fileURLToPath } from 'node:url';

import { test } from '@playwright/test';

import { settled } from '../settled.ts';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));
/** The vehicle without its shadow. At three points a pixel it is 720 points wide. */
const VEHICLE = { x: 280, y: 185, width: 240, height: 150 };

test.use({ deviceScaleFactor: 3 });

for (const [name, camera] of [
  ['disk', ''],
  ['short', '&shutter=8000'],
  ['rolling', '&shutter=4000&readout=30'],
] as const) {
  test(`picture of rotors: ${name}`, async ({ page }) => {
    await page.goto(`?scenario=x500-hover&at=2.5&instruments=off&graphics=webgl2${camera}`);
    await settled(page);
    await page.screenshot({ path: `${PICTURES}rotors-${name}.png`, clip: VEHICLE });
  });
}
