/** The debug overlays, for the book's page about them (#41). */
import { fileURLToPath } from 'node:url';

import { test } from '@playwright/test';

import { settled } from '../settled.ts';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

test('picture of the overlays', async ({ page }) => {
  const flight = 'scenario=square&at=21.2&camera=orbit&overlays=all';
  await page.goto(`?${flight}&graphics=webgl2&instruments=off`);
  await settled(page);
  await page.locator('#scene').screenshot({ path: `${PICTURES}overlays-all.png` });
});
