/** What is around the flights, for the book's pages on the viewer (#83, #65). */
import { fileURLToPath } from 'node:url';

import { test } from '@playwright/test';

import { settled } from '../settled.ts';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

const VIEWS = [
  { name: 'wreck', query: 'scenario=x500-crash&at=11&camera=orbit' },
  { name: 'hills', query: 'scenario=fixed-wing/x8-foothills&at=60' },
  { name: 'clouds', query: 'scenario=fixed-wing/x8-foothills&at=60&clouds=scattered&camera=fpv' },
  { name: 'slung-load', query: 'scenario=x500-slung-load&at=2.2' },
];

for (const { name, query } of VIEWS) {
  test(`picture of ${name}`, async ({ page }) => {
    await page.goto(`?${query}&instruments=off&graphics=webgl2`);
    await settled(page);
    await page.locator('#scene').screenshot({ path: `${PICTURES}scenery-${name}.png` });
  });
}
