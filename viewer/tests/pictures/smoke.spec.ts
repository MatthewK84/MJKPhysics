/** Every example scenario flies without an error, and is not drawn grossly slower than before (#42). */
import { readdirSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { watch } from '../watch.ts';

const SCENARIOS = readdirSync(fileURLToPath(new URL('../../../scenarios/', import.meta.url)), {
  recursive: true,
  encoding: 'utf8',
})
  .filter((file) => file.endsWith('.toml'))
  .map((file) => file.slice(0, -'.toml'.length));

/** Frames that are timed. */
const FRAMES = 60;
/** Three times what CI's machines take on average, in software and without a graphics card. */
const LIMIT_MS = 300;

/** The mean time from one frame to the next, in milliseconds. */
async function frameTime(page: Page): Promise<number> {
  return page.evaluate(async (frames) => {
    const next = async (): Promise<number> => new Promise(requestAnimationFrame);
    const from = await next();
    let now = from;
    for (let frame = 0; frame < frames; frame += 1) {
      now = await next();
    }
    return (now - from) / frames;
  }, FRAMES);
}

for (const scenario of SCENARIOS) {
  test(`flies without an error, drawn in time: ${scenario}`, async ({ page, baseURL }) => {
    const problems = watch(page, baseURL ?? '');
    await page.goto(`?scenario=${scenario}&graphics=webgl2&quality=medium`);
    await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
    await expect(page.locator('#status')).toHaveText('Flying');
    const meanMs = await frameTime(page);
    process.stdout.write(`      ${scenario}: ${meanMs.toFixed(0)} ms a frame\n`);
    expect(meanMs).toBeLessThan(LIMIT_MS);
    // A slow machine takes longer to draw the frames than a short flight lasts.
    await expect(page.locator('#status')).toHaveText(/^(Flying|Ended)$/);
    expect(problems).toEqual([]);
  });
}
