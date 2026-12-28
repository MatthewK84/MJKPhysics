/** The ground that the graphics card draws, next to the heights that things land on (#62). */
import { expect, test } from '@playwright/test';

import type { GroundView } from './bench/results.ts';
import { measured } from './measured.ts';

/** The most that far ground may be off, in points of a picture 1080 high. */
const MOST_POINTS = { low: 30, medium: 16, high: 13, ultra: 8 } as const;
/** Where the finest level is drawn, a point of this small picture itself stands for more than that. */
const NEAR_M = 0.2;

for (const [quality, most] of Object.entries(MOST_POINTS)) {
  test(`the ground is drawn where the engine has it, without holes: ${quality}`, async ({
    page,
  }) => {
    const query = `graphics=webgl2&quality=${quality}`;
    const views = (await measured(page, query, 'terrain')) as readonly GroundView[];
    expect(views).toHaveLength(4);
    for (const { eyeM, points, holes, nearM, levels } of views) {
      const from = `from ${String(eyeM)} m`;
      expect(points, from).toBeGreaterThan(100_000);
      expect(holes, from).toBe(0);
      expect(nearM, from).toBeLessThan(NEAR_M);
      expect(Math.max(...levels.map((level) => level.points)), from).toBeLessThan(most);
    }
  });
}
