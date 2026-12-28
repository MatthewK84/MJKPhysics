/**
 * Pausing, stepping, slowing and turning back a flight in the built page (#40). Whatever is done with
 * its time, the flight must be the one that `mjk run` or `mjk replay` flies.
 *
 * Needs `npm run build`, and `cargo build -p mjk-cli --release --locked`.
 */
import { execFileSync } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

const ROOT = fileURLToPath(new URL('../../../', import.meta.url));
const MJK = path.join(ROOT, 'target/release/mjk');
const SCENARIO = 'crazyflie-hover';

/** The flight's time that the page shows, in milliseconds. */
async function shownMs(page: Page): Promise<number> {
  return Math.round(parseFloat(await page.locator('#clock').innerText()) * 1000);
}

/** Moves the slider to `ms` and waits for the flight to be there. */
async function seek(page: Page, ms: number): Promise<void> {
  await page.getByRole('slider', { name: 'Moment of the flight' }).fill(String(ms));
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect.poll(() => shownMs(page)).toBe(ms);
}

test('a flight whose time is paused, stepped, slowed and turned back is still the same', async ({
  page,
}) => {
  await page.goto(`?scenario=${SCENARIO}&quality=low`);
  await expect(page.locator('#status')).toHaveText('Flying');
  await page.keyboard.press('Space');
  await expect(page.locator('#status')).toHaveText('Paused');
  const paused = await shownMs(page);
  await page.keyboard.press('Period');
  await expect.poll(() => shownMs(page)).toBe(paused + 1);
  await page.keyboard.press('Shift+Period');
  await expect.poll(() => shownMs(page)).toBe(paused + 21);
  await page.getByRole('button', { name: 'Step' }).click();
  await expect.poll(() => shownMs(page)).toBe(paused + 22);

  const speed = page.getByRole('combobox', { name: 'Speed' });
  await speed.selectOption('4×');
  await page.getByRole('button', { name: 'Play' }).click();
  await expect.poll(() => shownMs(page)).toBeGreaterThan(4000);
  await seek(page, 1500);
  await speed.selectOption('0.1×');
  await page.getByRole('button', { name: 'Play' }).click();
  await page.waitForTimeout(1000);
  expect(await shownMs(page)).toBeLessThan(2000);
  await speed.selectOption('4×');
  await expect(page.locator('#status')).toHaveText('Ended', { timeout: 60_000 });
  const fingerprint = await page.locator('#fingerprint').innerText();
  const run = execFileSync(MJK, ['run', path.join(ROOT, 'scenarios', `${SCENARIO}.toml`)]);
  expect(run.toString()).toContain(`final fingerprint ${fingerprint}`);

  await seek(page, 19_000);
  await expect(page.locator('#fingerprint')).toHaveText('–');
  await page.getByRole('button', { name: 'Play' }).click();
  await expect(page.locator('#fingerprint')).toHaveText(fingerprint);
});

test('a pilot can take over from an earlier moment, and the flight saved is the new one', async ({
  page,
}) => {
  await page.goto(`?scenario=${SCENARIO}&quality=low`);
  await expect(page.locator('#mode')).toHaveText('Mission');
  const take = page.getByRole('button', { name: 'Take control' });
  await take.click();
  await page.keyboard.down('ArrowRight');
  await page.waitForTimeout(1500);
  await page.keyboard.up('ArrowRight');
  await page.keyboard.press('Space');
  await expect(page.locator('#status')).toHaveText('Paused');
  const flown = await shownMs(page);

  // Flown again, it stands still where it had got to.
  await seek(page, flown - 500 - (flown % 10));
  await expect(page.locator('#mode')).toHaveText('Replay');
  await page.keyboard.press('Space');
  await expect(page.locator('#note')).toContainText('This is as far as it was flown');
  expect(await shownMs(page)).toBe(flown);

  const back = flown - 1000 - (flown % 10);
  await seek(page, back);
  await take.click();
  await expect(page.locator('#mode')).toHaveText('Position');
  await page.keyboard.down('ArrowLeft');
  await page.keyboard.press('Space');
  await expect.poll(() => shownMs(page)).toBeGreaterThan(back + 300);
  await page.getByRole('button', { name: 'End flight' }).click();
  await expect(page.locator('#status')).toHaveText('Ended');
  const waiting = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save flight' }).click();
  execFileSync(MJK, ['replay', await (await waiting).path()]);

  const fingerprint = await page.locator('#fingerprint').innerText();
  await page.getByRole('button', { name: 'Replay' }).click();
  await expect(page.locator('#fingerprint')).toHaveText('–');
  await expect(page.locator('#fingerprint')).toHaveText(fingerprint, { timeout: 60_000 });
  await expect(page.getByRole('alert')).toBeHidden();
});
