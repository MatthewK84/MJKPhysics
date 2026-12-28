/** The same moment of the same flight at four times of day, and in mist, for the book's Daylight page. */
import { fileURLToPath } from 'node:url';

import { test } from '@playwright/test';

import { settled } from '../settled.ts';

// The size leaves 800 by 450 points to the scene, below and above the page's bars.
test.use({ viewport: { width: 800, height: 574 } });

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

const WEATHERS = [
  { name: 'noon', query: 'light=noon' },
  { name: 'afternoon', query: 'light=afternoon' },
  { name: 'evening', query: 'light=evening' },
  { name: 'sunset', query: 'light=sunset' },
  { name: 'mist', query: 'light=7:00&fog=mist' },
];

for (const { name, query } of WEATHERS) {
  test(`picture of ${name}`, async ({ page }) => {
    // WebGL2 on every computer, so that a repeat differs as little as possible.
    await page.goto(`?scenario=square&at=2.5&${query}&graphics=webgl2&instruments=off`);
    await settled(page);
    await page.locator('#scene').screenshot({ path: `${PICTURES}daylight-${name}.png` });
  });
}
