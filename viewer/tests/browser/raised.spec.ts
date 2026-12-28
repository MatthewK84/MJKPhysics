/** Dust and spray are as much as the air along the ground raises (#67). */
import { expect, test } from '@playwright/test';

import type { RaisedView } from './bench/results.ts';
import { measured } from './measured.ts';
import { withWebGpu } from './webgpu.ts';

function expectRaised({ formulas, spray, dust }: RaisedView): void {
  expect(formulas.map(({ name }) => name)).toEqual(['dust', 'spray', 'end', 'out']);
  for (const { name, off } of formulas) {
    expect(off, name).toBeLessThan(0.003);
  }
  // The thinnest clouds are left out, and the oldest fade.
  expect(spray).toBeGreaterThan(0.8);
  expect(spray).toBeLessThan(1.1);
  // As many rotor radii up, the X500 presses more on each square meter of its disks than the Crazyflie does.
  expect(dust.x500).toBeGreaterThan(0.04);
  expect(dust.crazyflie).toBeLessThan(dust.x500 / 8);
  expect(dust.paved).toBeLessThan(dust.x500 / 10);
}

test('rotors raise dust and spray as their thrust asks for', async ({ page }) => {
  expectRaised((await measured(page, 'graphics=webgl2', 'raised')) as RaisedView);
});

test('and they do with WebGPU', async ({ baseURL }) => {
  await withWebGpu(baseURL ?? '', async (page) => {
    expectRaised((await measured(page, 'graphics=webgpu', 'raised')) as RaisedView);
  });
});
