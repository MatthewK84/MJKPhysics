/**
 * Saved flights and the camera's path in a browser (#70). Without one, see `tests/replay.test.ts` and
 * `tests/unit/replay.test.ts`.
 *
 * Needs `npm run build`.
 */
import { readFileSync } from 'node:fs';

import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

const LOOK = 'graphics=webgl2&quality=low&instruments=off';

/** The text of the element with this id. */
function shown(page: Page, id: string): Promise<string> {
  return page.locator(`#${id}`).innerText();
}

/** Moves the slider to `timeMs`, and waits until the flight is there. */
async function go(page: Page, timeMs: number): Promise<void> {
  await page.locator('#moment').fill(String(timeMs));
  await expect(page.locator('#clock')).toContainText((timeMs / 1000).toFixed(3));
}

test('a flight is saved, opened again, looked at from end to end, and ends as it did', async ({
  page,
}) => {
  await page.goto(`?scenario=x500-hover&at=6&${LOOK}`);
  await expect(page.locator('#status')).toHaveText('Paused');
  await page.getByRole('button', { name: 'Take control' }).click();
  await page.getByRole('button', { name: 'Play' }).click();
  await page.keyboard.down('ArrowRight');
  await expect(page.locator('#time')).toHaveText(/^8\./, { timeout: 60_000 });
  await page.keyboard.up('ArrowRight');
  await page.getByRole('button', { name: 'End flight' }).click();
  await expect(page.locator('#status')).toHaveText('Ended');
  const fingerprint = await shown(page, 'fingerprint');
  const saving = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save flight' }).click();
  const file = await (await saving).path();

  await page.goto(`?${LOOK}&at=0`);
  await page.getByRole('button', { name: 'Film' }).click();
  await page.locator('#flight-file').setInputFiles(file);
  await page.waitForURL(/flight=opened/);
  await expect(page.locator('#mode')).toHaveText('Replay');
  await expect(page.locator('#scenario')).toHaveValue('x500-hover');
  await expect(page.locator('#seed')).toBeDisabled();
  await page.getByRole('button', { name: 'Pause' }).click();
  // All of it is there before it has been watched.
  const lengthMs = Number(await page.locator('#moment').getAttribute('max'));
  await go(page, 10 * Math.floor(lengthMs / 10 - 10));
  await page.getByRole('button', { name: 'Play', exact: true }).click();
  await expect(page.locator('#status')).toHaveText('Ended');
  expect(await shown(page, 'fingerprint')).toBe(fingerprint);
  expect(readFileSync(file, 'utf8')).toContain(`"final_hash":"${fingerprint}"`);
});

test('keys are laid, followed, kept when the page opens again, saved and opened', async ({
  page,
}) => {
  await page.goto(`?scenario=x500-hover&at=6&camera=observer&${LOOK}`);
  await expect(page.locator('#status')).toHaveText('Paused');
  await page.keyboard.press('f');
  const list = page.locator('#film-list');
  await expect(list).toBeVisible();
  await expect(list).toContainText('No keys yet.');
  await go(page, 1000);
  await page.keyboard.press('k');
  await go(page, 5000);
  await page.getByRole('button', { name: 'Add key' }).click();
  const rows = page.locator('#path-keys tr');
  await expect(rows).toHaveCount(2);
  await page.getByRole('button', { name: 'Go key 1' }).click();
  await expect(page.locator('#clock')).toContainText('1.000');
  await page.keyboard.press('6');
  await expect(page.locator('#camera')).toHaveValue('path');

  const saving = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save path' }).click();
  const file = await (await saving).path();
  await page.reload();
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect(rows).toHaveCount(2);
  await page.keyboard.press('f');
  await page.getByRole('button', { name: 'Remove key 1' }).click();
  await expect(rows).toHaveCount(1);
  await page.locator('#path-file').setInputFiles(file);
  await expect(rows).toHaveCount(2);
  await page.getByRole('button', { name: 'Clear' }).click();
  await expect(rows).toHaveCount(0);
});

test('a file that is none is refused in words, and the list of the picture closes this one', async ({
  page,
}) => {
  await page.goto(`?scenario=x500-hover&at=1&${LOOK}`);
  await page.getByRole('button', { name: 'Film' }).click();
  const wrong = { name: 'a.json', mimeType: 'application/json', buffer: Buffer.from('{}') };
  await page.locator('#flight-file').setInputFiles(wrong);
  await expect(page.locator('#film-note')).toContainText('format_version is not 3');
  await page.locator('#path-file').setInputFiles(wrong);
  await expect(page.locator('#film-note')).toContainText('not a camera path');
  await page.getByRole('button', { name: 'Picture' }).click();
  await expect(page.locator('#film-list')).toBeHidden();
  await expect(page.locator('#picture-list')).toBeVisible();
});

test('a tab without an opened flight says so', async ({ page }) => {
  await page.goto(`?flight=opened&${LOOK}`);
  await expect(page.locator('#reason')).toContainText('No flight was opened in this tab.');
});
