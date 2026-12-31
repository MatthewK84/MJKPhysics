/**
 * The film of the README, by the page's own export (#84): `assets/readme/film.sh` runs this and joins the clips.
 *
 * Without a graphics card each clip takes some minutes.
 */
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

const CLIPS = fileURLToPath(new URL('../../dist/film/', import.meta.url));
const LOOK = 'graphics=webgl2&quality=medium&instruments=off&size=800x450';
const RATE = '25';
/** Drawing goes on until the last picture is encoded. */
const FILMED = { timeout: 1_800_000 };

test.describe.configure({ timeout: 2_400_000 });

/** Films the flight on the page from its start to its end. */
async function film(page: Page, name: string): Promise<void> {
  await expect(page.locator('#graphics')).toHaveAttribute('data-detail', 'loaded', FILMED);
  await page.keyboard.press('f');
  await page.locator('#film-rate').selectOption(RATE);
  const saving = page.waitForEvent('download', FILMED);
  await page.getByRole('button', { name: 'Export video' }).click();
  await (await saving).saveAs(`${CLIPS}${name}.webm`);
}

for (const { name, query, endS, nearer } of [
  { name: 'load', query: 'scenario=x500-slung-load&camera=orbit', endS: 5, nearer: 250 },
  { name: 'crash', query: 'scenario=x500-crash', endS: 7.5, nearer: 0 },
] as const) {
  test(`film of the ${name}`, async ({ page }) => {
    await page.goto(`?${query}&at=${(endS - 0.001).toFixed(3)}&${LOOK}`);
    await expect(page.locator('#status')).toHaveText('Paused', FILMED);
    // Only a pilot can end a flight before its time.
    await page.getByRole('button', { name: 'Take control' }).click();
    await page.getByRole('button', { name: 'Step' }).click();
    await page.getByRole('button', { name: 'End flight' }).click();
    await expect(page.locator('#status')).toHaveText('Ended');
    await page.locator('#scene').hover();
    await page.mouse.wheel(0, -nearer);
    await film(page, name);
  });
}

test('film of the launch', async ({ page }) => {
  // Nobody can take over an aircraft with wings, so `mjk` recorded the beginning of its flight.
  await page.goto(`?light=afternoon&${LOOK}`);
  await page.keyboard.press('f');
  await page.locator('#flight-file').setInputFiles(`${CLIPS}launch.json`);
  await page.waitForURL(/flight=opened/);
  await expect(page.locator('#status')).toHaveText('Ended', FILMED);
  await film(page, 'launch');
});
