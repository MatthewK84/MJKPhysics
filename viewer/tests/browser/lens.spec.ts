/** The lens of the camera on the vehicle, measured in the drawn picture (#38). */
import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { frameOf, lensAngle, lensLight, lensRadius, straightness } from '../../src/cameras/lens.ts';
import type { LensView, LensViews } from './bench/results.ts';

async function measure(page: Page): Promise<LensViews> {
  await page.goto('http://localhost:4174/tests/browser/bench/index.html?measure=lens&light=noon');
  const result = page.locator('#result');
  await expect(result).not.toHaveText('', { timeout: 90_000 });
  return JSON.parse((await result.textContent()) ?? '') as LensViews;
}

/** How many points of the picture one focal length is. */
function focalOf(view: LensView, { widthPoints, heightPoints }: LensViews): number {
  const { shown } = frameOf(view.fovDeg, widthPoints / heightPoints, straightness(view.bend));
  return heightPoints / 2 / shown;
}

test('a lens puts each angle where its formula says, and darkens the edge as much', async ({
  page,
}) => {
  const seen = await measure(page);
  expect(seen.views.map(({ bend }) => bend)).toEqual([0, 0.5, 1]);
  for (const view of seen.views) {
    const k = straightness(view.bend);
    const focal = focalOf(view, seen);
    const placed = view.points.map(({ angleRad, directionRad, right, up }) => {
      const radius = focal * lensRadius(angleRad, k);
      const across = radius * Math.cos(directionRad);
      const above = radius * Math.sin(directionRad);
      const whole =
        Math.abs(across) < seen.widthPoints / 2 - 10 &&
        Math.abs(above) < seen.heightPoints / 2 - 10;
      return { whole, offPoints: Math.hypot(right - across, up - above) };
    });
    // A ball cut off by the picture's edge has its middle elsewhere.
    const whole = placed.filter((ball) => ball.whole);
    expect(whole.length).toBeGreaterThan(15);
    expect(Math.max(...whole.map(({ offPoints }) => offPoints))).toBeLessThan(0.25);
    for (const { right, up, light } of view.sky) {
      const falls = lensLight(lensAngle(Math.hypot(right, up) / focal, k), k);
      expect(Math.abs(light - (1 + view.bend * (falls - 1)))).toBeLessThan(0.02);
    }
  }
  // Going from one way of drawing to the other is hardly seen: a bent lens draws more points, so the
  // finest edges are a little sharper, by 0.52%. Blades cut by the wrong rows of a rolling shutter would
  // add 0.5%.
  expect(seen.leastBent).toBeLessThan(0.0075);
});

test('the address turns the fisheye on', async ({ page }) => {
  await page.goto(
    '?scenario=x500-hover&at=8&graphics=webgl2&camera=fpv&instruments=off&quality=medium',
  );
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
  const ordinary = await page.locator('#scene').screenshot();
  await page.goto(
    '?scenario=x500-hover&at=8&graphics=webgl2&camera=fpv&lens=fisheye&instruments=off&quality=medium',
  );
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
  expect((await page.locator('#scene').screenshot()).equals(ordinary)).toBe(false);
  await expect(page.locator('#status')).toHaveText('Paused');
});
