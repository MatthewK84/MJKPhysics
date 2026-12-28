/** The page before, during and after trouble, on the three displays of ADR 0007 (#42). */
import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { drawn } from '../settled.ts';
import { expectPage, open } from './compare.ts';

const DISPLAYS = [
  { width: 1366, height: 768 },
  { width: 1920, height: 1080 },
  { width: 2560, height: 1440 },
] as const;
const ENGINE = '**/*.wasm';

/** At the flight's first moment, when the plots have nothing to show yet. */
async function empty(page: Page): Promise<void> {
  await open(page, 'at=0');
}

/** While the engine is on its way, which here it always is. */
async function loading(page: Page): Promise<void> {
  await page.route(ENGINE, () => undefined);
  await open(page, '', 'Loading');
}

/** After the engine could not be loaded. */
async function failed(page: Page): Promise<void> {
  await page.route(ENGINE, (route) => route.abort());
  await open(page, '', 'Failed');
}

/** After the worker stopped answering, always at the same moment: just as the flight goes on. */
async function stale(page: Page): Promise<void> {
  await open(page, 'at=2.5');
  await page.workers()[0]?.evaluate(() => {
    const { buffer } = new WebAssembly.Memory({ initial: 1, maximum: 1, shared: true });
    addEventListener('message', () => {
      Atomics.wait(new Int32Array(buffer), 0, 0);
    });
  });
  await page.keyboard.press('Space');
  await expect(page.locator('#status')).toHaveText('Stale');
  await drawn(page);
}

const STATES = { empty, loading, failed, stale } as const;

for (const [name, enter] of Object.entries(STATES)) {
  for (const display of DISPLAYS) {
    const size = `${String(display.width)}x${String(display.height)}`;
    test(`the page is as expected: ${name} at ${size}`, async ({ page }) => {
      await page.setViewportSize(display);
      await enter(page);
      await expectPage(page, `${name}-${size}`);
    });
  }
}
