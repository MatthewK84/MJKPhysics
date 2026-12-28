/**
 * The instruments and plots in the built page, and what they cost (#40).
 *
 * Needs `npm run build`, and `cargo build -p mjk-cli --release --locked`.
 */
import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import type { InstrumentCost } from './bench/results.ts';
import { measured } from './measured.ts';

const LARGE = { width: 1920, height: 1080 };

function isCost(answer: unknown): answer is InstrumentCost {
  return typeof answer === 'object' && answer !== null && 'meanMs' in answer;
}

/** The number that the instrument with this id shows. */
async function shown(page: Page, id: string): Promise<number> {
  return parseFloat(await page.locator(`#${id}`).innerText());
}

/** The values beside the names in the heading of the plot called `title`. */
async function headed(page: Page, title: string): Promise<readonly string[]> {
  return page.locator('.plot', { hasText: title }).locator('dd').allInnerTexts();
}

/** How many points of a plot's canvas have been drawn on. */
async function drawnPoints(page: Page, title: string): Promise<number> {
  const canvas = page.locator('.plot', { hasText: title }).locator('canvas');
  return canvas.evaluate((plot) => {
    if (!(plot instanceof HTMLCanvasElement)) {
      return 0;
    }
    const { data } = plot.getContext('2d')?.getImageData(0, 0, plot.width, plot.height) ?? {};
    return data === undefined
      ? 0
      : data.filter((value, index) => index % 4 === 3 && value > 0).length;
  });
}

test('instruments and plots take less than 1 ms of a picture at 1080p', async ({ page }) => {
  await page.setViewportSize(LARGE);
  const cost = await measured(page, '', 'instruments');
  expect(isCost(cost)).toBe(true);
  if (isCost(cost)) {
    test.info().annotations.push({ type: 'cost', description: JSON.stringify(cost) });
    expect(cost.plots).toBe(6);
    expect(cost.meanMs).toBeLessThan(1);
  }
});

test('in a steady hover the instruments show what a hover is', async ({ page }) => {
  await page.setViewportSize(LARGE);
  await page.goto('?scenario=hover&at=8&graphics=webgl2&quality=low');
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect(page.locator('#hud-mode')).toHaveText('Mission');
  await expect.poll(() => shown(page, 'ground-speed')).toBeLessThan(0.5);
  expect(await shown(page, 'height')).toBeGreaterThan(1);
  const [volts, amperes] = [await shown(page, 'voltage'), await shown(page, 'current')];
  expect(volts).toBeGreaterThan(9);
  expect(volts).toBeLessThan(12.7);
  // The motors draw the battery's current among them.
  await expect.poll(async () => (await headed(page, 'Motor current')).join()).not.toContain('–');
  const motors = (await headed(page, 'Motor current')).map(Number);
  expect(motors).toHaveLength(4);
  expect(Math.abs(motors.reduce((sum, motor) => sum + motor, 0) - amperes)).toBeLessThan(0.1);
  // The rotors carry the vehicle's weight.
  const thrusts = (await headed(page, 'Thrust')).map(Number);
  expect(Math.max(...thrusts) - Math.min(...thrusts)).toBeLessThan(0.5);
  await expect.poll(() => drawnPoints(page, 'Attitude')).toBeGreaterThan(500);
});

test('a motor without a current shows none, and the pointer reads an earlier moment', async ({
  page,
}) => {
  await page.setViewportSize(LARGE);
  await page.goto('?scenario=crazyflie-hover&at=4&graphics=webgl2&quality=low');
  await expect(page.locator('#voltage')).not.toHaveText('–');
  await expect(page.locator('#current')).toHaveText('–');
  await expect.poll(async () => headed(page, 'Motor current')).toEqual(['–', '–', '–', '–']);
  await expect(page.locator('#span')).toHaveText('10 s, grid 2 s');
  const plot = page.locator('.plot', { hasText: 'Height' }).locator('canvas');
  const box = await plot.boundingBox();
  await plot.hover({ position: { x: 44 + 0.2 * ((box?.width ?? 0) - 50), y: 40 } });
  await expect(page.locator('#span')).toHaveText(/^at (1\.99|2\.0[01]) s$/);
  await page.mouse.move(10, 10);
  await expect(page.locator('#span')).toHaveText('10 s, grid 2 s');
});

test('the instruments can be put away, and make room for the setup', async ({ page }) => {
  await page.setViewportSize(LARGE);
  await page.goto('?scenario=crazyflie-hover&at=1&graphics=webgl2&instruments=off&quality=low');
  const [hud, plots] = [page.locator('#hud'), page.locator('#telemetry')];
  const button = page.getByRole('button', { name: 'Instruments' });
  await expect(button).toBeEnabled();
  await expect(hud).toBeHidden();
  await expect(plots).toBeHidden();
  await page.keyboard.press('i');
  await expect(hud).toBeVisible();
  await expect(plots).toBeVisible();
  await expect(page.locator('#height')).not.toHaveText('–');
  await page.getByRole('button', { name: 'Setup' }).click();
  await expect(plots).toBeHidden();
  await page.getByRole('button', { name: 'Setup' }).click();
  await expect(plots).toBeVisible();
  await button.click();
  await expect(hud).toBeHidden();
});
