/** The setup panel for a radio, for the book's Pilot input page (#39). */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';

import { RADIO, connect, simulateDevices } from '../simulated-pads.ts';

const PICTURES = fileURLToPath(new URL('../../../docs/src/images/', import.meta.url));

// As wide as the page is made for.
test.use({ viewport: { width: 1280, height: 680 } });

test('picture of the setup panel', async ({ page }) => {
  await simulateDevices(page);
  await page.goto('?scenario=hover&graphics=webgl2&quality=medium');
  await expect(page.locator('#mode')).toHaveText('Mission', { timeout: 60_000 });
  await connect(page, { ...RADIO, axes: [0.4, -0.2, 0.1, 0, -1, 0, 0, 0] });
  await page.getByRole('button', { name: 'Take control' }).click();
  await page.waitForTimeout(1000);
  await page.getByRole('button', { name: 'End flight' }).click();
  await page.getByRole('button', { name: 'Setup' }).click();
  await page.locator('#mode-input').selectOption({ label: 'Axis 5 as a switch' });
  await expect(page.locator('.live').first()).toHaveAttribute('title', /^\d+%$/);
  await page.screenshot({ path: `${PICTURES}pilot-setup.png` });
});
