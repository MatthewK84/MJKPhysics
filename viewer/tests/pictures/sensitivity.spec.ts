/** Small changes that the comparison must notice, so that a pass means something (#42). */
import { test } from '@playwright/test';

import { expectOtherPage, expectOtherScene, open } from './compare.ts';

const MOMENT = 'scenario=square&instruments=off';

test('a flight 20 ms further on is another picture', async ({ page }) => {
  await open(page, `${MOMENT}&at=2.52`);
  await expectOtherScene(page, 'quadrotor');
});

test('another time of day is another picture', async ({ page }) => {
  await open(page, `${MOMENT}&at=2.5&light=evening`);
  await expectOtherScene(page, 'quadrotor');
});

test('one color of the page, a little different, is another picture', async ({ page }) => {
  await page.setViewportSize({ width: 1366, height: 768 });
  await open(page, 'at=0');
  await page.addStyleTag({ content: ':root { --text-muted: #7f8896 !important; }' });
  await expectOtherPage(page, 'empty-1366x768');
});
