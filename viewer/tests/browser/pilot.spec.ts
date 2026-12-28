/**
 * Flying by hand in the built page (#39): from the keyboard, a gamepad and a radio, and that a
 * flight flown by hand is the same flight when it is flown again, here and by `mjk replay`.
 *
 * Needs `npm run build`, and `cargo build -p mjk-cli --release --locked`. The devices are simulated:
 * CI has none.
 */
import { execFileSync } from 'node:child_process';
import { readFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { RADIO, connect, move, simulateDevices } from '../simulated-pads.ts';
import type { SimulatedPad } from '../simulated-pads.ts';

const ROOT = fileURLToPath(new URL('../../../', import.meta.url));

const GAMEPAD: SimulatedPad = {
  id: 'Test pad (STANDARD GAMEPAD Vendor: 0000 Product: 0000)',
  mapping: 'standard',
  axes: [0, 0, 0, 0],
  pressed: [],
};

/** Presses "Save flight" and returns the file's path. */
async function savedFlight(page: Page): Promise<string> {
  const waiting = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save flight' }).click();
  const download = await waiting;
  expect(download.suggestedFilename()).toBe('crazyflie-hover-flight.json');
  return download.path();
}

/** The names of the commands in the run log at `file`, in order, each once in a row. */
function modesFlown(file: string): readonly string[] {
  const names = readFileSync(file, 'utf8').matchAll(/"command":\{"([a-z]+)"/g);
  const all = Array.from(names, ([, name]) => name ?? '');
  return all.filter((name, index) => name !== all[index - 1]);
}

test('a flight flown from the keyboard replays to the same fingerprint, here and natively', async ({
  page,
}) => {
  const problems: string[] = [];
  page.on('pageerror', (error) => problems.push(error.message));
  await page.goto('?scenario=crazyflie-hover&quality=low');
  await expect(page.locator('#mode')).toHaveText('Mission');
  await page.getByRole('button', { name: 'Take control' }).click();
  await expect(page.locator('#mode')).toHaveText('Position');
  for (const mode of ['Altitude', 'Angle', 'Acro', 'Position']) {
    const keys = ['KeyW', 'ArrowRight', 'KeyD', 'ArrowUp'];
    for (const key of keys) {
      await page.keyboard.down(key);
    }
    await page.waitForTimeout(300);
    for (const key of keys) {
      await page.keyboard.up(key);
    }
    await page.keyboard.press('KeyM');
    await expect(page.locator('#mode')).toHaveText(mode);
  }
  await page.getByRole('button', { name: 'End flight' }).click();
  await expect(page.locator('#status')).toHaveText('Ended');
  const fingerprint = await page.locator('#fingerprint').innerText();

  const file = await savedFlight(page);
  expect(modesFlown(file)).toEqual(['position', 'altitude', 'angle', 'acro', 'position']);
  expect(readFileSync(file, 'utf8')).toContain(`"final_hash":"${fingerprint}"`);
  // Fails, and so does this test, if any sample, checkpoint or the end differs.
  execFileSync(path.join(ROOT, 'target/release/mjk'), ['replay', file]);

  await page.getByRole('button', { name: 'Replay' }).click();
  await expect(page.locator('#mode')).toHaveText('Replay');
  await page.keyboard.press('3');
  await expect(page.locator('#status')).toHaveText('Ended', { timeout: 60_000 });
  await expect(page.locator('#fingerprint')).toHaveText(fingerprint);
  await expect(page.getByRole('alert')).toBeHidden();
  expect(problems).toEqual([]);
});

test('a gamepad is chosen when it appears, changes modes, and holds the place when it is gone', async ({
  page,
}) => {
  await simulateDevices(page);
  await page.goto('?scenario=crazyflie-hover&quality=low');
  await expect(page.locator('#mode')).toHaveText('Mission');
  await connect(page, GAMEPAD);
  await expect(page.locator('#input option:checked')).toHaveText('Test pad');
  await page.getByRole('button', { name: 'Take control' }).click();
  await move(page, { ...GAMEPAD, axes: [0, -1, 0, 0], pressed: [3] });
  await expect(page.locator('#mode')).toHaveText('Altitude');
  await page.waitForTimeout(300);
  await move(page, undefined);
  await expect(page.locator('#note')).toContainText('Input lost');
  await expect(page.locator('#mode')).toHaveText('Position');
  await move(page, GAMEPAD);
  await expect(page.locator('#note')).toHaveText('');
  await page.getByRole('button', { name: 'End flight' }).click();
  const file = await savedFlight(page);
  expect(modesFlown(file)).toEqual(['position', 'altitude', 'position']);
  const log = readFileSync(file, 'utf8');
  expect(log).toContain('{"altitude":{"roll":0.0,"pitch":0.0,"yaw":0.0,"throttle":1.0}}');
  expect(log).toMatch(/"inputs":\[.*\{"position":\{"roll":0\.0,[^}]*\}\}\}\]/);
});

test('a radio is calibrated, given a switch for its modes, and known again', async ({ page }) => {
  await simulateDevices(page);
  await page.goto('?scenario=crazyflie-hover&quality=low');
  await connect(page, RADIO);
  await page.getByRole('button', { name: 'Setup' }).click();
  const calibrate = page.locator('#calibrate');
  await calibrate.click();
  await calibrate.click();
  await expect(page.locator('#calibrate-hint')).toContainText('Not moved to both ends: roll');
  await calibrate.click();
  for (const end of [-0.5, 0.5]) {
    await move(page, { ...RADIO, axes: [end, end, end, end, -1, 0, 0, 0] });
    // A few pictures, so that the page has read the axes.
    await page.waitForTimeout(200);
  }
  await calibrate.click();
  await expect(page.locator('#calibrate-hint')).toContainText('Calibrated.');
  // Half of the axis is the whole stick now.
  await expect(page.locator('.live').first()).toHaveAttribute('title', '100%');
  await page.locator('#mode-input').selectOption({ label: 'Axis 5 as a switch' });
  await page.locator('#switch-low').selectOption('Acro');
  await page.getByRole('spinbutton', { name: 'Yaw rate in acro' }).fill('360');
  await page.getByRole('spinbutton', { name: 'Yaw rate in acro' }).blur();

  await page.reload();
  await expect(page.locator('#mode')).toHaveText('Mission');
  await connect(page, { ...RADIO, axes: [0, 0, 0, 0.5, -1, 0, 0, 0] });
  await page.getByRole('button', { name: 'Take control' }).click();
  await expect(page.locator('#mode')).toHaveText('Acro');
  await page.waitForTimeout(100);
  await move(page, { ...RADIO, axes: [0, 0, 0, 0, 0, 0, 0, 0] });
  await expect(page.locator('#mode')).toHaveText('Altitude');
  await page.getByRole('button', { name: 'End flight' }).click();
  const log = readFileSync(await savedFlight(page), 'utf8');
  expect(log).toContain('{"acro":{"rates_rad_s":[0.0,0.0,6.283185307179586],"throttle":0.0}}');
});

test('with the free camera the letters move the camera and the arrows still fly', async ({
  page,
}) => {
  await page.goto('?scenario=crazyflie-hover&camera=free&quality=low');
  await expect(page.locator('#mode')).toHaveText('Mission');
  await page.getByRole('button', { name: 'Take control' }).click();
  await page.keyboard.down('KeyW');
  await page.keyboard.down('ArrowUp');
  await page.waitForTimeout(600);
  await page.getByRole('button', { name: 'End flight' }).click();
  const log = readFileSync(await savedFlight(page), 'utf8');
  expect(log).toContain('"pitch":-1.0,"yaw":0.0,"throttle":0.0');
  expect(log).not.toMatch(/"throttle":-?(0\.\d*[1-9]|1\.0)/);
});

test('a flight that comes down ends there, and says how fast it was', async ({ page }) => {
  await page.goto('?scenario=crazyflie-hover&quality=low');
  await expect(page.locator('#mode')).toHaveText('Mission');
  await page.getByRole('button', { name: 'Take control' }).click();
  await page.keyboard.press('KeyM');
  await page.keyboard.press('KeyM');
  await expect(page.locator('#mode')).toHaveText('Angle');
  await page.keyboard.down('KeyS');
  await expect(page.locator('#status')).toHaveText('Ended');
  await expect(page.locator('#touchdown')).toHaveText(/^Came down at \d+\.\d m\/s$/);
});

test('a page that is hidden asks the vehicle to hold its place', async ({ page }) => {
  await page.goto('?scenario=crazyflie-hover&quality=low');
  await expect(page.locator('#mode')).toHaveText('Mission');
  await page.getByRole('button', { name: 'Take control' }).click();
  await page.keyboard.press('KeyM');
  await expect(page.locator('#mode')).toHaveText('Altitude');
  await page.keyboard.down('KeyD');
  await page.waitForTimeout(500);
  await page.evaluate(() => {
    Object.defineProperty(document, 'hidden', { value: true });
    document.dispatchEvent(new Event('visibilitychange'));
    // A hidden page draws nothing. This one does, so it is kept busy for a few readings instead.
    const until = performance.now() + 200;
    while (performance.now() < until);
  });
  await page.waitForTimeout(100);
  await page.getByRole('button', { name: 'End flight' }).click();
  const file = await savedFlight(page);
  expect(modesFlown(file)).toEqual(['position', 'altitude', 'position', 'altitude']);
});

test('a radio and a press that come before the page is ready are not lost', async ({ page }) => {
  await simulateDevices(page);
  // Holds the page's own script back, as a slow computer does while the graphics start.
  let ready = (): void => undefined;
  const held = new Promise<void>((resolve) => {
    ready = resolve;
  });
  await page.route('**/*.js', async (route) => {
    await held;
    await route.continue();
  });
  await page.goto('?scenario=crazyflie-hover&quality=low', { waitUntil: 'commit' });
  await expect(page.locator('#input')).toBeDisabled();
  await connect(page, RADIO);
  const pressing = page.getByRole('button', { name: 'Setup' }).click();
  await page.waitForTimeout(300);
  ready();
  await pressing;
  await expect(page.locator('#input option:checked')).toHaveText('EdgeTX Test radio Joystick');
  await expect(page.locator('#calibrate')).toBeVisible();
});

test('an aircraft on a route says that it cannot be flown by hand, and goes on', async ({
  page,
}) => {
  await page.goto('?scenario=fixed-wing/x8-rectangle&quality=low');
  await expect(page.locator('#status')).toHaveText('Flying');
  await expect(page.locator('#note')).toHaveText(/^This aircraft flies its route by itself\./);
  await expect(page.getByRole('button', { name: 'Take control' })).toBeHidden();
  // Going back does not offer it either.
  await page.getByRole('button', { name: 'Pause' }).click();
  await page.getByRole('slider').press('Home');
  await expect(page.locator('#time')).toHaveText('0.0 s');
  await expect(page.getByRole('button', { name: 'Take control' })).toBeHidden();
  await expect(page.locator('#mode')).toHaveText('Mission');
});
