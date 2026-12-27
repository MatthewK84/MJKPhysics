/** Comparing what the page shows with the pictures in expected/ (#42). */
import { expect } from '@playwright/test';
import type { Locator, Page } from '@playwright/test';

/**
 * How much a picture may differ. Drawn twice by the same browser it does not differ at all, so this
 * is only for processors that round differently. The threshold is Playwright's measure of a color
 * difference as the eye sees it: 0.02 is about 5 of 255 levels of brightness.
 */
const TOLERANCE = { threshold: 0.02, maxDiffPixels: 25 } as const;

/**
 * Leaves out what the page measures of itself, which is different every time. It takes no room either,
 * because its width would move what is beside it.
 */
const WITHOUT_MEASURED = '#rate, #slowest, #age, #overlay-cost, #cost { display: none; }';

/**
 * Opens `query` in WebGL2, which every computer can draw, and waits until it shows `status`. The higher
 * levels of quality smooth edges with the pictures before, so no two of their pictures are the same.
 */
export async function open(page: Page, query: string, status = 'Paused'): Promise<void> {
  await page.goto(`?graphics=webgl2&quality=medium&${query}`);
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

/**
 * Has the browser lay out the menus again. Chromium places a menu's text by the font it has at first, and
 * may leave it there when the page's own font arrives: a pixel higher or lower, as it happens.
 */
async function layOutMenus(page: Page): Promise<void> {
  await page.locator('select').evaluateAll((menus) => {
    for (const { style } of menus) {
      style.setProperty('display', 'none');
    }
    document.body.getBoundingClientRect();
    for (const { style } of menus) {
      style.removeProperty('display');
    }
  });
}

/** A picture of `shown`, without what the page measures of itself. */
async function pictureOf(page: Page, shown: Page | Locator): Promise<Buffer> {
  await layOutMenus(page);
  return shown.screenshot({
    animations: 'disabled',
    style: WITHOUT_MEASURED,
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
