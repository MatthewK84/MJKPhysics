/** One moment of a hover as three cameras and a fisheye see it, for the book's Cameras page (#38). */
import { fileURLToPath } from 'node:url';

import { test } from '@playwright/test';

import { settled } from '../settled.ts';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

const VIEWS = [
  { name: 'orbit', query: 'camera=orbit' },
  { name: 'observer', query: 'camera=observer' },
  { name: 'fpv', query: 'camera=fpv' },
  { name: 'fisheye', query: 'camera=fpv&lens=fisheye' },
];

for (const { name, query } of VIEWS) {
  test(`picture of ${name}`, async ({ page }) => {
    await page.goto(`?scenario=x500-hover&at=8&graphics=webgl2&${query}`);
    await settled(page);
    await page.locator('#scene').screenshot({ path: `${PICTURES}camera-${name}.png` });
  });
}
