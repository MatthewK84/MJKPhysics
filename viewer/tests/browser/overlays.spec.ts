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

type Point = readonly [right: number, up: number];

/** A place seen from the south: meters east of the vehicle, above it and north of it. */
type Place = readonly [east: number, up: number, north: number];

/**
 * Where each arrow of the made-up moment begins and ends, worked out by hand from its numbers, the
 * example quadrotor's scales (20 N, 1 N, 0.5 N m and 5 m/s for 1 m) and a front that points east.
 */
const ARROWS: Readonly<Record<string, readonly [from: Place, to: Place]>> = {
  // At the center of pressure. The center of mass is 5.2 mm below the origin of the airframe's file.
  drag: [
    [0, 0.0152, 0],
    [-0.6, 0.0152, 0],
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
  // The front right rotor: 159 mm to the front and to the right, and 40 mm up.
  rotor_force_0: [
    [0.159, 0.0402, -0.159],
    [0.359, 0.5402, -0.159],
  ],
};

function isViews(answer: unknown): answer is readonly ArrowView[] {
  return Array.isArray(answer);
}

function isCost(answer: unknown): answer is OverlayCost {
  return typeof answer === 'object' && answer !== null && 'drawn' in answer;
}

/** Where the lens of `view` puts `place`, in points right of and above the middle. */
function seen([east, up, north]: Place, { bend, fovDeg }: ArrowView): Point {
  const k = straightness(bend);
  const { shown } = frameOf(fovDeg, PICTURE.width / PICTURE.height, k);
  const across = Math.hypot(east, up);
  const angle = Math.atan2(across, AWAY_M + north);
  const radius = (lensRadius(angle, k) * PICTURE.height) / 2 / shown;
  return across === 0 ? [0, 0] : [(radius * east) / across, (radius * up) / across];
}

/**
 * How far the painted points of `view` go past the end of its arrow, and how far they are to a side of
 * it on average, in points. An arrow is smooth at its edges, so its last few points have less than its
 * color.
 */
function beyondEnd(
  { points }: ArrowView,
  [from, to]: readonly [Point, Point],
): { readonly past: number; readonly aside: number } {
  const [right, up] = [to[0] - from[0], to[1] - from[1]];
  const long = Math.hypot(right, up);
  const places = points.map(([x, y]) => ({
    past: ((x - to[0]) * right + (y - to[1]) * up) / long,
    aside: ((x - to[0]) * up - (y - to[1]) * right) / long,
  }));
  const aside = places.reduce((sum, place) => sum + place.aside, 0) / places.length;
  return { past: Math.max(...places.map(({ past }) => past)), aside };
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
      const { past, aside } = beyondEnd(view, [seen(arrow[0], view), seen(arrow[1], view)]);
      const found = `${view.name}, bend ${String(view.bend)}: ${String(past)}, ${String(aside)}`;
      expect(past, found).toBeLessThan(1);
      expect(past, found).toBeGreaterThan(-6);
      expect(Math.abs(aside), found).toBeLessThan(0.5);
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
  // At a higher quality no two pictures are the same: edges are smoothed over many.
  await page.goto(
    '?scenario=hover&at=8&graphics=webgl2&quality=medium&overlays=thrust&instruments=off',
  );
  await expect(page.locator('#status')).toHaveText('Paused');
  await expect(page.locator('#rate')).toHaveText(/^\d+ fps$/);
  const picture = async (): Promise<string> =>
    (await page.locator('#scene').screenshot()).toString('base64');
  const [list, thrust] = [
    page.locator('#overlay-list'),
    page.getByRole('button', { name: 'Rotor forces' }),
  ];
  const click = async (pressed: 'true' | 'false'): Promise<void> => {
    await page.keyboard.press('o');
    await expect(list).toBeVisible();
    await thrust.click();
    await expect(thrust).toHaveAttribute('aria-pressed', pressed);
    await page.keyboard.press('o');
    await expect(list).toBeHidden();
  };
  await expect(list).toBeHidden();
  const on = await picture();
  await click('false');
  await expect.poll(async () => (await picture()) === on).toBe(false);
  await click('true');
  await expect.poll(async () => (await picture()) === on).toBe(true);
  await page.keyboard.press('o');
  await expect.poll(() => listed(page, 'thrust')).toMatch(/^FR \d\.\d\d RL \d\.\d\d FL/);
  await expect(page.locator('#overlay-thrust-scale')).toHaveText('20 N');
  await expect.poll(() => listed(page, 'centers')).toBe('CGCP');
});

test('what a vehicle does not have is a dash', async ({ page }) => {
  await page.goto('?scenario=crazyflie-hover&at=1&graphics=webgl2&overlays=all&instruments=off');
  await page.getByRole('button', { name: 'Overlays' }).click();
  await expect.poll(() => listed(page, 'velocity')).toMatch(/^\d\.\d\d$/);
  expect(await listed(page, 'drag')).toBe('–');
  expect(await listed(page, 'centers')).toBe('CGCP –');
});
