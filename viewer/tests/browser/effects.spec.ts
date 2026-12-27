/** Each effect does to simple things what the light would (#66). */
import { expect, test } from '@playwright/test';

import type { EffectsSeen } from './bench/results.ts';
import { measured } from './measured.ts';

/**
 * The light left on open ground beside a ball that lies on it, `radii` from where it touches: the ball
 * hides the share (R / D)³ of the sky's, D being the distance to its middle.
 */
function lightBesideBall(radii: number): number {
  return 1 - 1 / Math.hypot(radii, 1) ** 3;
}

test('shade, edges, rotors and glare are what the light makes of them', async ({ page }) => {
  const seen = (await measured(page, '', 'effects')) as EffectsSeen;

  // The shade stops short of what is far away, so it is a little too weak.
  for (const { radii, light } of seen.shade) {
    const expected = lightBesideBall(radii);
    expect(light, `${String(radii)} radii`).toBeGreaterThan(expected);
    expect(light, `${String(radii)} radii`).toBeLessThan(expected + 0.06);
  }

  // Pictures before this one smooth edges to within a quarter of what one alone is off.
  expect(seen.edges.history).toBeLessThan(seen.edges.rough / 4);

  // A turning rotor leaves nothing behind, and is as dark as it should be.
  for (const { left, shown } of seen.trails) {
    expect(Math.abs(left)).toBeLessThan(0.002);
    expect(shown).toBeCloseTo(1, 2);
  }

  // Glare moves light and makes none. Some of it falls beside the picture.
  expect(seen.glare.total).toBeGreaterThan(0.99);
  expect(seen.glare.total).toBeLessThanOrEqual(1.001);
  expect(1 - seen.glare.kept).toBeGreaterThan(0.01);
  expect(1 - seen.glare.kept).toBeLessThan(0.03);
});
