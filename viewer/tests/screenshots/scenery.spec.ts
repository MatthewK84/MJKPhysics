/** What is around two flights, for the book's Viewer page (#83). */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

const VIEWS = [
  { name: 'wreck', query: 'scenario=x500-crash&at=11&camera=orbit' },
  { name: 'slung-load', query: 'scenario=x500-slung-load&at=2.2' },
];

for (const { name, query } of VIEWS) {
  test(`picture of ${name}`, async ({ page }) => {
    await page.goto(`?${query}&instruments=off&graphics=webgl2`);
    await expect(page.locator('#status')).toHaveText('Paused', { timeout: 60_000 });
    await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/, { timeout: 60_000 });
    await page.locator('#scene').screenshot({ path: `${PICTURES}scenery-${name}.png` });
  });
}
