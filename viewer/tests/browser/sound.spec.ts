/**
 * The rotors' sound in a browser (#69). What it sounds like is checked without one: see `tests/sound.test.ts`.
 *
 * Needs `npm run build`.
 */
import { expect, test } from '@playwright/test';

import type { SoundHeard } from './bench/results.ts';
import { measured } from './measured.ts';

test("the browser's audio thread plays a rotor at the pitch of its blades", async ({ page }) => {
  const { expectedHz, hz, peak } = (await measured(page, '', 'sound')) as SoundHeard;
  expect(Math.abs(hz - expectedHz)).toBeLessThan(0.2);
  expect(peak).toBeGreaterThan(0.01);
});

test('the sound is off until it is asked for, and the button and the key turn it', async ({
  page,
}) => {
  const errors: string[] = [];
  page.on('pageerror', (error) => errors.push(error.message));
  await page.goto('?scenario=x500-hover&graphics=webgl2&quality=low&instruments=off');
  const sound = page.getByRole('button', { name: 'Sound' });
  await expect(sound).toBeEnabled();
  await expect(sound).toHaveAttribute('aria-pressed', 'false');
  await sound.click();
  await expect(sound).toHaveAttribute('aria-pressed', 'true');
  await page.keyboard.press('n');
  await expect(sound).toHaveAttribute('aria-pressed', 'false');
  await page.keyboard.press('n');
  await expect(sound).toHaveAttribute('aria-pressed', 'true');
  // A sound that could not start turns the button off and says why in its title.
  await expect(sound).toHaveAttribute('title', 'Key N');
  await expect(sound).toBeEnabled();
  expect(errors).toEqual([]);
});
