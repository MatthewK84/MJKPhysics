/**
 * Films in a browser (#70), encoded and played by Chromium. Without one, see `tests/unit/export.test.ts`.
 *
 * Needs `npm run build`.
 */
import { readFileSync } from 'node:fs';

import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { pictureTimes, tagsOf } from '../ebml.ts';

/** 0.8 s of flight at the size that the address asks for, seen from the vehicle, which moves the most. */
const FLIGHT = 'scenario=x500-hover&at=0.799&size=256x144&camera=fpv';
const LOOK = 'graphics=webgl2&quality=low&instruments=off';
const RATE = 25;

/** Ends the flight after 0.8 s, and gives its fingerprint. */
async function shortFlight(page: Page): Promise<string> {
  await page.goto(`?${FLIGHT}&${LOOK}`);
  await expect(page.locator('#status')).toHaveText('Paused');
  await page.getByRole('button', { name: 'Take control' }).click();
  await page.getByRole('button', { name: 'Step' }).click();
  await expect(page.locator('#clock')).toContainText('0.800');
  await page.getByRole('button', { name: 'End flight' }).click();
  await expect(page.locator('#status')).toHaveText('Ended');
  await page.keyboard.press('f');
  await page.locator('#film-rate').selectOption(String(RATE));
  return page.locator('#fingerprint').innerText();
}

async function exported(page: Page): Promise<Uint8Array> {
  const saving = page.waitForEvent('download', { timeout: 120_000 });
  await page.getByRole('button', { name: 'Export video' }).click();
  return readFileSync(await (await saving).path());
}

/** What the browser's player finds in a film: its size, its length and how bright a few of its moments are. */
interface Played {
  readonly size: readonly number[];
  readonly lengthS: number;
  readonly brightness: readonly number[];
}

/** Plays a film that was handed over as text, because a page takes no bytes. */
async function play([film, timesS]: readonly [string, readonly number[]]): Promise<Played> {
  const video = document.createElement('video');
  video.src = `data:video/webm;base64,${film}`;
  const reached = async (name: string): Promise<void> => {
    await new Promise((resolve, reject) => {
      video.addEventListener(name, resolve, { once: true });
      video.addEventListener('error', () => {
        reject(new Error(video.error?.message));
      });
    });
  };
  await reached('loadeddata');
  const canvas = new OffscreenCanvas(video.videoWidth, video.videoHeight);
  const context = canvas.getContext('2d');
  const brightness: number[] = [];
  for (const timeS of timesS) {
    video.currentTime = timeS;
    await reached('seeked');
    context?.drawImage(video, 0, 0);
    const picture = context?.getImageData(0, 0, canvas.width, canvas.height);
    const data = Array.from(picture?.data ?? [0]);
    brightness.push(data.reduce((sum, value) => sum + value, 0) / data.length);
  }
  const size = [video.videoWidth, video.videoHeight];
  return { size, lengthS: video.duration, brightness };
}

test('a film has a picture of each moment and ends where the flight did', async ({ page }) => {
  test.slow();
  const fingerprint = await shortFlight(page);
  const film = await exported(page);
  // The first picture is of the flight's start and the last of its end, so there is one more than 0.8 × 25.
  const times = Array.from({ length: 21 }, (_, index) => (1000 * index) / RATE);
  expect(pictureTimes(film)).toEqual(times);
  expect(tagsOf(film)).toMatchObject({ TITLE: 'x500-hover', FINGERPRINT: fingerprint });
  const text = Buffer.from(film).toString('base64');
  const played = await page.evaluate(play, [text, [0.01, 0.41, 0.81]] as const);
  expect(played.size).toEqual([256, 144]);
  expect(played.lengthS).toBeCloseTo(21 / RATE, 3);
  for (const brightness of played.brightness) {
    expect(brightness).toBeGreaterThan(60);
  }
  // The page is as it was before, and films the same again: nothing hangs on how fast it draws.
  await expect(page.locator('#status')).toHaveText('Ended');
  await expect(page.locator('#clock')).toContainText('0.800');
  expect(Buffer.from(await exported(page)).equals(film)).toBe(true);
});

test('a film is stopped, and the page goes on', async ({ page }) => {
  await shortFlight(page);
  await page.getByRole('button', { name: 'Export video' }).click();
  await expect(page.locator('.strip')).toHaveAttribute('inert');
  await page.keyboard.press('f');
  await page.getByRole('button', { name: 'Stop' }).click();
  await expect(page.locator('#film-progress')).toHaveText('Stopped. There is no video.');
  await expect(page.getByRole('button', { name: 'Export video' })).toBeEnabled();
  await page.getByRole('button', { name: 'Replay' }).click();
  await expect(page.locator('#status')).toHaveText('Ended');
});
