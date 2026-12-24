/** Fixed moments of the example scenarios, as each camera, light and overlay shows them (#42). */
import { test } from '@playwright/test';

import { expectPage, expectScene, open } from './compare.ts';

const SCENES = {
  quadrotor: 'scenario=square&at=2.5',
  crazyflie: 'scenario=crazyflie-hover&at=2.5',
  x500: 'scenario=x500-hover&at=2.5',
  'figure-eight': 'scenario=figure-eight&at=10',
  noon: 'scenario=square&at=2.5&light=noon',
  evening: 'scenario=square&at=2.5&light=evening',
  orbit: 'scenario=x500-hover&at=2.5&camera=orbit&shutter=8000',
  'rolling-shutter': 'scenario=x500-hover&at=2.5&camera=orbit&shutter=4000&readout=30',
  fpv: 'scenario=square&at=10&camera=fpv&tilt=-30',
  fisheye: 'scenario=square&at=10&camera=fpv&lens=fisheye',
  observer: 'scenario=square&at=2.5&camera=observer',
  free: 'scenario=square&at=2.5&camera=free',
  overlays: 'scenario=square&at=21.2&camera=orbit&overlays=all',
} as const;

for (const [name, query] of Object.entries(SCENES)) {
  test(`the scene is as expected: ${name}`, async ({ page }) => {
    await open(page, `${query}&instruments=off`);
    await expectScene(page, name);
  });
}

const PANELS = { 'overlay-list': 'Overlays', setup: 'Setup' } as const;

for (const [name, button] of Object.entries(PANELS)) {
  test(`the panel is as expected: ${name}`, async ({ page }) => {
    await page.setViewportSize({ width: 1366, height: 768 });
    await open(page, 'scenario=square&at=5&overlays=thrust,velocity');
    await page.getByRole('button', { name: button }).click();
    await expectPage(page, name);
  });
}
