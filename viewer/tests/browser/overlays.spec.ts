/**
 * The debug overlays: where they are in a picture, what the list says, and what they cost (#41).
 *
 * Needs `npm run build`, and `cargo build -p mjk-cli --release --locked`.
 */
import { expect, test } from '@playwright/test';
import type { Page } from '@playwright/test';

import { frameOf, lensRadius, straightness } from '../../src/cameras/lens.ts';
import { ARROWS_PICTURE as PICTURE, AWAY_M } from './bench/results.ts';
import type { ArrowView, OverlayCost } from './bench/results.ts';
import { measured } from './measured.ts';

const LARGE = { width: 1920, height: 1080 };

/** A place seen from the south: meters east of the vehicle, above it and north of it. */
type Place = readonly [east: number, up: number, north: number];

/**
 * Where each arrow of the made-up moment begins and ends, worked out by hand from its numbers, the
 * example quadrotor's scales (20 N, 1 N, 0.5 N m and 5 m/s for 1 m) and a front that points east.
 */
const ARROWS: Readonly<Record<string, readonly [from: Place, to: Place]>> = {
  drag: [
    [0, 0, 0],
    [-0.6, 0, 0],
  ],
  aero_force: [
    [0, 0, 0],
    [0.45, 0.7, 0.3],
  ],
  aero_moment: [
    [0, 0, 0],
    [0.6, -0.4, 0],
  ],
  velocity: [
    [0, 0, 0],
    [-0.6, -0.2, 0],
  ],
  // The front right rotor, 159 mm to the front and to the right.
  rotor_force_0: [
    [0.159, 0.03, -0.159],
    [0.359, 0.53, -0.159],
  ],
};

function isViews(answer: unknown): answer is readonly ArrowView[] {
  return Array.isArray(answer);
}

function isCost(answer: unknown): answer is OverlayCost {
  return typeof answer === 'object' && answer !== null && 'drawn' in answer;
}

/** Where the lens of `view` puts `place`, in points right of and above the middle. */
function seen([east, up, north]: Place, { bend, fovDeg }: ArrowView): readonly [number, number] {
  const k = straightness(bend);
  const { shown } = frameOf(fovDeg, PICTURE.width / PICTURE.height, k);
  const across = Math.hypot(east, up);
  const angle = Math.atan2(across, AWAY_M + north);
  const radius = (lensRadius(angle, k) * PICTURE.height) / 2 / shown;
  return across === 0 ? [0, 0] : [(radius * east) / across, (radius * up) / across];
}

/** The painted point farthest from `from`. */
function end({ points }: ArrowView, from: readonly [number, number]): readonly [number, number] {
  const away = ([right, up]: readonly [number, number]): number =>
    Math.hypot(right - from[0], up - from[1]);
  return points.reduce((most, point) => (away(point) > away(most) ? point : most), from);
}

/** The keys of the entry called `name`, as the list says them. */
async function listed(page: Page, name: string): Promise<string> {
  return (await page.locator(`#overlay-${name}-keys`).innerText()).replace(/\s+/g, ' ').trim();
}

test("every arrow shows the engine's own numbers, where either lens puts them", async ({
  page,
}) => {
  const views = await measured(page, 'measure=arrows', 'overlays');
  if (!isViews(views)) {
    throw new Error('the bench has no arrows');
  }
  // Two lenses, five vectors and an axis. The forces of the row are not each other's sum.
  expect(views).toHaveLength(12);
  for (const view of views) {
    // Painted in the very color of its token, after the camera's tone mapping.
    expect(view.points.length, view.name).toBeGreaterThan(40);
    const arrow = ARROWS[view.name];
    if (arrow !== undefined) {
      const [from, to] = arrow.map((place) => seen(place, view));
      const tip = end(view, from ?? [0, 0]);
      const off = Math.hypot(tip[0] - (to?.[0] ?? 0), tip[1] - (to?.[1] ?? 0));
      expect(off, `${view.name}, bend ${String(view.bend)}: ${tip.join()}`).toBeLessThan(4);
    }
  }
});

test('all overlays take less than 1 ms of a picture at 1080p', async ({ page }) => {
  await page.setViewportSize(LARGE);
  const cost = await measured(page, 'measure=cost', 'overlays');
  expect(isCost(cost)).toBe(true);
  if (isCost(cost)) {
    test.info().annotations.push({ type: 'cost', description: JSON.stringify(cost) });
    const { update, drawn, empty } = cost;
    expect(update.meanMs + drawn.meanMs - empty.meanMs).toBeLessThan(1);
  }
});

test('the list turns overlays on and off, and says what the engine has', async ({ page }) => {
  await page.setViewportSize(LARGE);
  await page.goto('?scenario=hover&at=8&graphics=webgl2&overlays=thrust');
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
  const plain = await page.locator('#scene').screenshot();
  const list = page.locator('#overlay-list');
  await expect(list).toBeHidden();
  await page.keyboard.press('o');
  await expect(list).toBeVisible();
  const thrust = page.getByRole('button', { name: 'Rotor forces' });
  await expect(thrust).toHaveAttribute('aria-pressed', 'true');
  await expect.poll(() => listed(page, 'thrust')).toMatch(/^FR \d\.\d\d RL \d\.\d\d FL/);
  await expect(page.locator('#overlay-thrust-scale')).toHaveText('20 N');
  await expect.poll(() => listed(page, 'centers')).toBe('CGCP');
  await thrust.click();
  await expect(thrust).toHaveAttribute('aria-pressed', 'false');
  await page.keyboard.press('o');
  await expect(list).toBeHidden();
  await expect
    .poll(async () => (await page.locator('#scene').screenshot()).equals(plain))
    .toBe(false);
});

test('what a vehicle does not have is a dash', async ({ page }) => {
  await page.goto('?scenario=crazyflie-hover&at=1&graphics=webgl2&overlays=all&instruments=off');
  await page.getByRole('button', { name: 'Overlays' }).click();
  await expect.poll(() => listed(page, 'velocity')).toMatch(/^\d\.\d\d$/);
  expect(await listed(page, 'drag')).toBe('–');
  expect(await listed(page, 'centers')).toBe('CGCP –');
});
