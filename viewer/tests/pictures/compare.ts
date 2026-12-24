/** Comparing what the page shows with the pictures in expected/ (#42). */
import { expect } from '@playwright/test';
import type { Locator, Page } from '@playwright/test';

/**
 * How much a picture may differ. Drawn twice by the same browser it does not differ at all, so this
 * is only for processors that round differently. The threshold is Playwright's measure of a color
 * difference as the eye sees it: 0.02 is about 5 of 255 levels of brightness.
 */
const TOLERANCE = { threshold: 0.02, maxDiffPixels: 25 } as const;

/** What the page measures of itself, which is different every time. */
const MEASURED = ['#rate', '#slowest', '#age', '#overlay-cost', '#cost'] as const;

/** Opens `query` in WebGL2, which every computer can draw, and waits until it shows `status`. */
export async function open(page: Page, query: string, status = 'Paused'): Promise<void> {
  await page.goto(`?graphics=webgl2&${query}`);
  await expect(page.locator('#status')).toHaveText(status);
  await drawn(page);
}

/** Waits until the page has drawn what it has. */
export async function drawn(page: Page): Promise<void> {
  // The rate shows after a second of frames.
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
  await page.evaluate(async () => {
    await document.fonts.ready;
    for (let frame = 0; frame < 3; frame += 1) {
      await new Promise(requestAnimationFrame);
    }
  });
}

/** A picture of `shown`, without what the page measures of itself. */
async function pictureOf(page: Page, shown: Page | Locator): Promise<Buffer> {
  return shown.screenshot({
    animations: 'disabled',
    mask: MEASURED.map((id) => page.locator(id)),
    timeout: 120_000,
  });
}

/** Fails unless the scene is as in expected/`name`.png. */
export async function expectScene(page: Page, name: string): Promise<void> {
  const picture = await pictureOf(page, page.locator('#scene'));
  expect(picture).toMatchSnapshot(`${name}.png`, TOLERANCE);
}

/** Fails unless the whole page is as in expected/`name`.png. */
export async function expectPage(page: Page, name: string): Promise<void> {
  expect(await pictureOf(page, page)).toMatchSnapshot(`${name}.png`, TOLERANCE);
}

/** Fails if the scene could pass for expected/`name`.png. */
export async function expectOtherScene(page: Page, name: string): Promise<void> {
  const picture = await pictureOf(page, page.locator('#scene'));
  expect(picture).not.toMatchSnapshot(`${name}.png`, TOLERANCE);
}

/** Fails if the whole page could pass for expected/`name`.png. */
export async function expectOtherPage(page: Page, name: string): Promise<void> {
  expect(await pictureOf(page, page)).not.toMatchSnapshot(`${name}.png`, TOLERANCE);
}
