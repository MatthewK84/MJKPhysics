/**
 * The built page in a browser (#34).
 *
 * Needs `npm run build`, and `cargo build -p mjk-cli --release --locked` for the flight to compare
 * with. It checks the flight, not the drawing's speed or look: CI has no graphics card.
 */
import { execFileSync } from 'node:child_process';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { settled } from '../settled.ts';
import { watch } from '../watch.ts';

const ROOT = fileURLToPath(new URL('../../../', import.meta.url));

/** The fingerprint `mjk run` prints at the end of the scenario called `name`, flown with `options`. */
function nativeFingerprint(name: string, ...options: readonly string[]): string {
  const command = path.join(ROOT, 'target/release/mjk');
  const file = path.join(ROOT, 'scenarios', `${name}.toml`);
  const output = execFileSync(command, ['run', file, ...options], { encoding: 'utf8' });
  const found = /final fingerprint ([0-9a-f]{16})/.exec(output)?.[1];
  if (found === undefined) {
    throw new Error(`mjk run printed no fingerprint:\n${output}`);
  }
  return found;
}

test('a flight watched in the browser is the flight mjk run flies', async ({ page, baseURL }) => {
  const problems = watch(page, baseURL ?? '');
  await page.goto('?scenario=crazyflie-hover&quality=low');
  await expect(page.locator('#status')).toHaveText('Flying');
  await expect(page.locator('#graphics')).toHaveText(/^(WebGPU|WebGL2)$/);
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
  await expect(page.locator('#status')).toHaveText('Ended', { timeout: 90_000 });
  await expect(page.locator('#time')).toHaveText('20.0 s');
  await expect(page.locator('#fingerprint')).toHaveText(nativeFingerprint('crazyflie-hover'));

  await page.getByRole('button', { name: 'Fly again' }).click();
  await expect(page.locator('#status')).toHaveText('Flying');
  await expect(page.locator('#fingerprint')).toHaveText('–');
  await expect(page.locator('#time')).toHaveText(/^[01]\.\d s$/);
  expect(problems).toEqual([]);
});

test('a link shares the scenario and the seed, which is the flight mjk run flies', async ({
  page,
  context,
}) => {
  await context.grantPermissions(['clipboard-read', 'clipboard-write']);
  await page.goto('?scenario=hover&at=1&light=noon&quality=low');
  const scenarios = page.locator('#scenario');
  await expect(scenarios.locator('optgroup[label="Skywalker X8"] option')).toHaveCount(5);
  await scenarios.selectOption('windy-hover');
  await expect(page).toHaveURL(/\?scenario=windy-hover&light=noon&quality=low$/);
  const seed = page.locator('#seed');
  await expect(seed).toHaveValue('14');
  await seed.fill('7');
  await seed.press('Enter');
  await expect(page).toHaveURL(/&seed=7$/);
  await expect(page.locator('#link')).toBeEnabled();
  await page.locator('#link').click();
  await expect(page.locator('#link')).toHaveText('Copied');

  const link = await page.evaluate(() => navigator.clipboard.readText());
  const other = await context.newPage();
  await other.goto(link);
  await expect(other.locator('#seed')).toHaveValue('7');
  await other.locator('#speed').selectOption('4');
  await expect(other.locator('#status')).toHaveText('Ended', { timeout: 90_000 });
  const native = nativeFingerprint('windy-hover', '--seed', '7');
  await expect(other.locator('#fingerprint')).toHaveText(native);
  expect(native).not.toBe(nativeFingerprint('windy-hover'));
});

test('a seed that is none is refused where it is typed', async ({ page }) => {
  await page.goto('?scenario=hover&at=1&quality=low');
  const seed = page.locator('#seed');
  await expect(seed).toBeEnabled();
  await seed.fill('seven');
  await seed.press('Enter');
  const said = await seed.evaluate((field: HTMLInputElement) => field.validationMessage);
  expect(said).toContain('a whole number from 0');
  expect(page.url()).not.toContain('seed=');
});

test('a scenario that is not there is refused, with the names that are', async ({ page }) => {
  await page.goto('?scenario=hovr&quality=low');
  await expect(page.locator('#status')).toHaveText('Failed');
  await expect(page.getByRole('alert')).toContainText('There is no scenario called "hovr"');
  await expect(page.getByRole('alert')).toContainText('square');
  await page.locator('#scenario').selectOption('hover');
  await expect(page.locator('#status')).toHaveText('Flying');
});

test('a short, rolling shutter is taken from the address, and an odd one is refused', async ({
  page,
  baseURL,
}) => {
  const problems = watch(page, baseURL ?? '');
  await page.goto('?scenario=x500-hover&shutter=2000&readout=16&quality=low');
  await expect(page.locator('#status')).toHaveText('Flying');
  await expect(page.locator('#time')).toHaveText(/^[1-9]\d*\.\d s$/);
  expect(problems).toEqual([]);
  await page.goto('?shutter=0');
  await expect(page.locator('#status')).toHaveText('Failed');
  await expect(page.getByRole('alert')).toContainText('"shutter" must be a number from 1');
});

/** The scene as it is now. Two of the same view are the same only below quality `high`, which smooths over time. */
async function picture(page: Page): Promise<string> {
  return (await page.locator('#scene').screenshot()).toString('base64');
}

test('switching through every camera in flight changes nothing about the flight', async ({
  page,
}) => {
  await page.goto('?scenario=crazyflie-hover&camera=free&instruments=off&quality=low');
  const menu = page.getByRole('combobox', { name: 'Camera' });
  await expect(menu).toHaveValue('free');
  await expect(page.locator('#status')).toHaveText('Flying');
  for (const [key, name] of ['chase', 'orbit', 'fpv', 'observer', 'free'].entries()) {
    await page.keyboard.press(String(key + 1));
    await expect(menu).toHaveValue(name);
    await page.mouse.move(300, 200);
    await page.mouse.down();
    await page.mouse.move(400, 250);
    await page.mouse.up();
    await page.mouse.wheel(0, 100);
  }
  await page.keyboard.down('w');
  await expect(page.locator('#status')).toHaveText('Ended', { timeout: 90_000 });
  await expect(page.locator('#fingerprint')).toHaveText(nativeFingerprint('crazyflie-hover'));
});

test('a camera chosen from the menu ends up where the address would put it', async ({ page }) => {
  const still = '?scenario=hover&at=12&instruments=off&quality=low';
  const views: string[] = [];
  for (const query of [`${still}&camera=observer`, still]) {
    await page.goto(query);
    await settled(page);
    views.push(await picture(page));
  }
  const [observed, chased] = views;
  expect(chased).not.toBe(observed);
  await page.getByRole('combobox', { name: 'Camera' }).selectOption('observer');
  await expect.poll(() => picture(page), { timeout: 60_000 }).toBe(observed);
  await page.goto('?camera=drone');
  await expect(page.getByRole('alert')).toContainText('There is no camera called "drone"');
  await expect(page.getByRole('alert')).toContainText('chase, orbit, fpv, observer, free');
});

test('dragging turns the orbit', async ({ page }) => {
  await page.goto('?scenario=hover&at=12&camera=orbit&instruments=off&quality=low');
  await settled(page);
  const before = await picture(page);
  await page.mouse.move(300, 200);
  await page.mouse.down();
  await page.mouse.move(500, 200);
  await page.mouse.up();
  await expect.poll(() => picture(page)).not.toBe(before);
});

test('an engine that does not load is reported, and trying again flies', async ({ page }) => {
  await page.route('**/*.wasm', (route) => route.abort());
  await page.goto('?quality=low');
  await expect(page.locator('#status')).toHaveText('Failed');
  await expect(page.getByRole('alert')).toContainText('The flight failed');
  await page.unroute('**/*.wasm');
  await page.getByRole('button', { name: 'Try again' }).click();
  await expect(page.locator('#status')).toHaveText('Flying');
  await expect(page.getByRole('alert')).toBeHidden();
});

test('graphics that the browser takes away are reported, and trying again flies', async ({
  page,
}) => {
  await page.goto('?quality=low');
  await expect(page.locator('#status')).toHaveText('Flying');
  await page.locator('#scene').evaluate((canvas: HTMLCanvasElement) => {
    canvas.getContext('webgl2')?.getExtension('WEBGL_lose_context')?.loseContext();
  });
  await expect(page.locator('#status')).toHaveText('Failed');
  await expect(page.getByRole('alert')).toContainText('The browser stopped the graphics');
  await page.getByRole('button', { name: 'Try again' }).click();
  await expect(page.locator('#status')).toHaveText('Flying');
});

/** Keeps the physics worker of `page` too busy to fly or answer for `ms`. */
async function hang(page: Page, ms: number): Promise<void> {
  const worker = page.workers()[0];
  await worker?.evaluate((busyMs) => {
    const until = performance.now() + busyMs;
    while (performance.now() < until);
  }, ms);
}

test('the page brings its own fonts, and flies without them if it must', async ({ page }) => {
  const [status, fonts] = [page.locator('#status'), '**/*.woff2'];
  const loaded = (): Promise<readonly string[]> =>
    page.evaluate(() =>
      Array.from(document.fonts, ({ family, status: state }) => `${family} ${state}`),
    );
  await page.goto('?scenario=hover&quality=low');
  await expect(status).toHaveText('Flying');
  expect(await loaded()).toEqual(['Inter loaded', 'JetBrains Mono loaded']);
  await page.route(fonts, (route) => route.abort());
  await page.reload();
  await expect(status).toHaveText('Flying');
  expect(await loaded()).toEqual(['Inter error', 'JetBrains Mono error']);
});

test('a flight that is not heard from is stale, until it is heard again', async ({ page }) => {
  const [status, age] = [page.locator('#status'), page.locator('#age')];
  await page.goto('?scenario=hover&quality=low');
  await expect(status).toHaveText('Flying');
  await expect(age).toBeEmpty();
  const silence = hang(page, 8000);
  await expect(status).toHaveText('Stale');
  await expect(age).toHaveText(/^[2-9] s$/);
  await silence;
  await expect(status).toHaveText('Flying');
  await expect(age).toBeEmpty();

  await page.keyboard.press('Space');
  await expect(status).toHaveText('Paused');
  await hang(page, 3000);
  expect(await status.innerText()).toBe('Paused');
});

test('a flight opened at a moment stands still there', async ({ page }) => {
  await page.goto('?scenario=hover&at=12&light=noon');
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect(page.locator('#time')).toHaveText('12.0 s');
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
  await expect(page.locator('#time')).toHaveText('12.0 s');
});

test('a moment past the end shows the end', async ({ page }) => {
  await page.goto('?scenario=crazyflie-hover&at=1000&quality=low');
  await expect(page.locator('#status')).toHaveText('Ended');
  await expect(page.locator('#time')).toHaveText('20.0 s');
  await expect(page.locator('#fingerprint')).toHaveText(nativeFingerprint('crazyflie-hover'));
});

test('the time of day, the fog and the clouds change in flight, and so does the address', async ({
  page,
}) => {
  await page.goto('?scenario=hover&at=1&light=noon&quality=medium');
  await expect(page.locator('#status')).toHaveText('Paused');
  await page.keyboard.press('p');
  const shown = page.locator('#hour-shown');
  await expect(shown).toHaveText('12:00');
  const before = await page.locator('#scene').screenshot();
  await page.getByRole('slider', { name: 'Daylight' }).fill('18.2');
  await expect(shown).toHaveText('18:15');
  await page.getByLabel('Fog').selectOption('mist');
  await page.getByLabel('Clouds').selectOption('broken');
  await expect(page).toHaveURL(
    /\?scenario=hover&at=1&light=18:15&quality=medium&fog=mist&clouds=broken$/,
  );
  await expect(page.locator('#status')).toHaveText('Paused');
  expect(before.equals(await page.locator('#scene').screenshot())).toBe(false);
});

test('a light that is not there is refused, with the names that are', async ({ page }) => {
  await page.goto('?light=midnight');
  await expect(page.locator('#status')).toHaveText('Failed');
  await expect(page.getByRole('alert')).toContainText(
    'or a time from 05:45 to 18:15, not "midnight"',
  );
  await expect(page.getByRole('alert')).toContainText('noon, afternoon, evening');
});
