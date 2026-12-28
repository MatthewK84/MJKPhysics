/** Fixed moments of the example scenarios, as each camera, light and overlay shows them (#42). */
import { test } from '@playwright/test';

import { drawn } from '../settled.ts';
import { expectPage, expectScene, open } from './compare.ts';

const SCENES = {
  quadrotor: 'scenario=square&at=2.5',
  crazyflie: 'scenario=crazyflie-hover&at=2.5',
  x500: 'scenario=x500-hover&at=2.5',
  'figure-eight': 'scenario=figure-eight&at=10',
  noon: 'scenario=square&at=2.5&light=noon',
  evening: 'scenario=square&at=2.5&light=evening',
  sunset: 'scenario=fixed-wing/x8-foothills&at=60&light=sunset',
  fog: 'scenario=square&at=2.5&light=7:00&fog=fog',
  orbit: 'scenario=x500-hover&at=2.5&camera=orbit&shutter=8000',
  'rolling-shutter': 'scenario=x500-hover&at=2.5&camera=orbit&shutter=4000&readout=30',
  fpv: 'scenario=square&at=10&camera=fpv&tilt=-30',
  fisheye: 'scenario=square&at=10&camera=fpv&lens=fisheye',
  observer: 'scenario=square&at=2.5&camera=observer',
  free: 'scenario=square&at=2.5&camera=free',
  x8: 'scenario=fixed-wing/x8-rectangle&at=5',
  overlays: 'scenario=square&at=21.2&camera=orbit&overlays=all',
  disks: 'scenario=x500-hover&at=8.9&camera=orbit&overlays=disks,flow',
  obstacles: 'scenario=x500-crash&at=4&camera=observer',
  wreck: 'scenario=x500-crash&at=11&camera=orbit',
  'slung-load': 'scenario=x500-slung-load&at=2.2',
  slope: 'scenario=x500-slope&at=25&camera=orbit',
  hillside: 'scenario=x500-hillside&at=72&camera=orbit',
  foothills: 'scenario=fixed-wing/x8-foothills&at=60',
} as const;

for (const [name, query] of Object.entries(SCENES)) {
  test(`the scene is as expected: ${name}`, async ({ page }) => {
    await open(page, `${query}&instruments=off`);
    await expectScene(page, name);
  });
}

/** Seen from as near as the orbiting camera goes, because an aircraft with wings is wide and thin. */
const CLOSE = {
  aerosonde: 'scenario=fixed-wing/aerosonde-speeds&at=5',
  elevons: 'scenario=fixed-wing/x8-rectangle&at=33.7&overlays=surfaces',
  loads: 'scenario=fixed-wing/x8-rectangle&at=33.7&overlays=disks,flow,lift,tufts',
} as const;

for (const [name, query] of Object.entries(CLOSE)) {
  test(`the aircraft is as expected: ${name}`, async ({ page }) => {
    await open(page, `${query}&camera=orbit&instruments=off`);
    await page.locator('#scene').hover();
    await page.mouse.wheel(0, -2000);
    await drawn(page);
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

test('the panel is as expected for an aircraft with wings: surface-list', async ({ page }) => {
  await page.setViewportSize({ width: 1366, height: 768 });
  await open(page, 'scenario=fixed-wing/aerosonde-speeds&at=12&overlays=surfaces');
  await page.getByRole('button', { name: 'Overlays' }).click();
  await expectPage(page, 'surface-list');
});
