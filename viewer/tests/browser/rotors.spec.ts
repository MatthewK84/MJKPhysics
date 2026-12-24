/** Turning propellers as drawn, measured in the picture by bench/ (#37). */
import { expect, test } from '@playwright/test';

import {
  bladeSpacing,
  blurShare,
  diskCoverage,
  smearCoverage,
} from '../../src/airframe/coverage.ts';
import type { BlurSteps, BlurView, BlurViews } from './bench/results.ts';
import { measured } from './measured.ts';

/** A picture holds 255 levels, so it can't say more exactly how much light a point lets through. */
const LEVELS = 0.012;

/** A readout time shifts each row's blades; the middle row is as it is without. */
function aheadOf(view: BlurView, angleRad: number, row: number): number {
  return angleRad - view.turnedRad - view.readoutRad * (row - 0.5);
}

test('a blurred propeller is as opaque as its blades cover', async ({ page }) => {
  const { propeller, views } = (await measured(page, 'measure=blur')) as BlurViews;
  const spacing = bladeSpacing(propeller);
  const blurred = views.filter(({ sweepRad }) => blurShare(propeller, sweepRad) === 1);
  expect(blurred.length).toBe(views.length - 2);
  for (const view of blurred) {
    for (const { atM, angleRad, row, opacity } of view.points) {
      const ahead = aheadOf(view, angleRad, row);
      const covered = smearCoverage(propeller, atM, ahead, view.sweepRad);
      expect(Math.abs(opacity - covered)).toBeLessThan(LEVELS);
    }
  }
  // From one blade spacing on, it is a disk: the same all around.
  const disks = blurred.filter(({ sweepRad }) => sweepRad >= spacing);
  expect(disks).toHaveLength(4);
  for (const { atM, opacity } of disks.flatMap(({ points }) => points)) {
    expect(Math.abs(opacity - diskCoverage(propeller, atM))).toBeLessThan(LEVELS);
  }
});

test('slow blades are solid, where the formula has them', async ({ page }) => {
  const { propeller, views } = (await measured(page, 'measure=blur')) as BlurViews;
  const solid = views.filter(({ sweepRad }) => blurShare(propeller, sweepRad) === 0);
  expect(solid).toHaveLength(2);
  for (const view of solid) {
    const covered = view.points.map(({ atM, angleRad, row }) =>
      smearCoverage(propeller, atM, aheadOf(view, angleRad, row), 1e-6),
    );
    // At a blade's edge, a point of the picture is partly covered.
    const same = view.points.filter(
      ({ opacity }, index) => Math.abs(opacity - (covered[index] ?? 0)) < LEVELS,
    );
    expect(covered.some((share) => share === 1)).toBe(true);
    expect(same.length).toBeGreaterThanOrEqual(view.points.length - 4);
  }
});

test('nothing pops as blades become a disk', async ({ page }) => {
  const { propeller, steps } = (await measured(page, 'measure=steps')) as BlurSteps;
  const shares = steps.map(({ sweepRad }) => blurShare(propeller, sweepRad));
  expect(shares.at(0)).toBe(0);
  expect(steps.at(-1)?.sweepRad).toBeGreaterThan(bladeSpacing(propeller));
  // A step is 2.5 rad/s with the shutter of the daylight presets.
  for (const [index, { most }] of steps.entries()) {
    expect(most).toBeLessThan(shares[index] === 1 ? 0.1 : 0.2);
  }
  // As a blur settles into a disk, no point changes by more than a level or two.
  const settling = steps.filter(({ sweepRad }) => sweepRad > 0.9 * bladeSpacing(propeller));
  expect(Math.max(...settling.map(({ most }) => most))).toBeLessThan(LEVELS);
  // Blades cover as much of the picture whatever they look like.
  const means = steps.map(({ mean }) => mean);
  expect(Math.min(...means) / Math.max(...means)).toBeGreaterThan(0.93);
});
