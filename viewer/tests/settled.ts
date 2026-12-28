/** Waiting for a picture that will not change by itself any more. */
import { expect } from '@playwright/test';
import type { Page } from '@playwright/test';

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

/** Waits until the paused flight on `page` is drawn, with the photos of the ground. */
export async function settled(page: Page): Promise<void> {
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect(page.locator('#graphics')).toHaveAttribute('data-detail', 'loaded');
  await drawn(page);
}
