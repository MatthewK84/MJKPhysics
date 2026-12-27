/** The clear sky, against sums done by hand and published daylight (#64). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { airPhase, hazePhase, heightAfter, toGround, toTop } from '../../src/sky/air.ts';
import { Air, ClearSky } from '../../src/sky/clear-sky.ts';
import { luminance } from '../../src/sky/color.ts';
import type { Rgb } from '../../src/sky/color.ts';
import { throughAir } from '../../src/sky/sunlight.ts';
import { Table } from '../../src/sky/table.ts';
import { airMass, standardSkyKlx, standardSunKlx } from './standard-sky.ts';

const AIR = new Air();
const UP = Math.PI / 2;

function near(actual: number, expected: number, within: number): void {
  assert.ok(Math.abs(actual - expected) <= within, `${String(actual)} is not ${String(expected)}`);
}

function sineOf(deg: number): number {
  return Math.sin((deg * Math.PI) / 180);
}

void test('a table gives its own places back, and lies between them', () => {
  const table = new Table(3, 5, (across, down) => [across, down, across + 2 * down]);
  near(table.at(0.5, 0.25, 2), 1, 1e-12);
  near(table.at(0.3, 0.6, 0), 0.3, 1e-12);
  near(table.at(0.3, 0.6, 2), 1.5, 1e-12);
  assert.equal(table.at(9, -9, 0), 1);
  assert.equal(table.at(9, -9, 1), 0);
});

void test('rays end where a sphere of 6360 km and 100 km of air on it say', () => {
  near(toTop(0, 1), 100, 1e-9);
  near(toTop(0, 0), Math.sqrt(6460 ** 2 - 6360 ** 2), 1e-9);
  near(toGround(10, -1) ?? 0, 10, 1e-9);
  assert.equal(toGround(10, 0), undefined);
  assert.equal(toGround(10, 0.1), undefined);
  near(heightAfter(2, 1, 3), 5, 1e-9);
  near(heightAfter(0, 0, 100), 100 ** 2 / (2 * 6360), 0.001);
});

void test('air and haze send on all the light they turn, over all directions', () => {
  const steps = 20_000;
  let [air, haze] = [0, 0];
  for (let step = 0; step < steps; step += 1) {
    const turn = -1 + (2 * (step + 0.5)) / steps;
    air += (4 * Math.PI * airPhase(turn)) / steps;
    haze += (4 * Math.PI * hazePhase(turn)) / steps;
  }
  near(air, 1, 1e-6);
  near(haze, 1, 1e-4);
});

void test('light from overhead loses what the depths of air, haze and ozone add up to', () => {
  // Scattered per kilometer times the height of each layer, and half the width of the ozone's.
  const haze = 0.1 * 1.2;
  const depths: Rgb = [
    5.802e-3 * 8 + haze * (680 / 550) ** -1.3 + 0.65e-3 * 15,
    13.558e-3 * 8 + haze + 1.881e-3 * 15,
    33.1e-3 * 8 + haze * (440 / 550) ** -1.3 + 0.085e-3 * 15,
  ];
  for (const [channel, share] of throughAir(0, 1).entries()) {
    near(share, Math.exp(-(depths[channel] ?? 0)), 0.005 * share);
  }
});

void test('sunlight is that of the standard very clear day', () => {
  for (const deg of [20, 35, 60, 90]) {
    const { sunKlx } = new ClearSky(AIR, deg);
    near(luminance(sunKlx) / standardSunKlx(deg), 1, 0.1);
  }
  near(airMass(90), 1, 0.001);
  near(airMass(30), 2, 0.01);
});

void test('skylight is that of the standard sky or more, which a low sun has too little of', () => {
  for (const [deg, more] of [
    [20, 1.8],
    [35, 1.5],
    [60, 1.2],
    [90, 1.1],
  ] as const) {
    const { skyKlx, groundKlx, sunKlx, sunUp } = new ClearSky(AIR, deg);
    near(luminance(skyKlx) / standardSkyKlx(deg), more, 0.1);
    near(luminance(groundKlx), luminance(sunKlx) * sineOf(deg) + luminance(skyKlx), 1e-9);
    near(sunUp, sineOf(deg), 1e-12);
  }
});

void test('no more light reaches the ground than comes in above the air', () => {
  for (const deg of [1, 10, 90]) {
    const { groundKlx } = new ClearSky(AIR, deg);
    assert.ok(luminance(groundKlx) < 133.8 * sineOf(deg) * 1.02);
  }
});

void test('the sky is blue overhead, white at the horizon, and orange where the sun sets', () => {
  const noon = new ClearSky(AIR, 60);
  const overhead = noon.toward(Math.PI, 1);
  assert.ok(overhead[2] / overhead[0] > 2.5);
  const horizon = noon.toward(Math.PI, 0);
  near(horizon[2] / horizon[0], 1.4, 0.2);
  assert.ok(luminance(horizon) > luminance(overhead));
  const evening = new ClearSky(AIR, 5);
  const sunset = evening.toward(0, 0);
  assert.ok(sunset[0] / sunset[2] > 5);
  assert.ok(luminance(sunset) > 10 * luminance(evening.toward(Math.PI, 0)));
});

void test('sunlight is redder when the sun is low', () => {
  const [high, low] = [new ClearSky(AIR, 60).sunKlx, new ClearSky(AIR, 10).sunKlx];
  assert.ok(low[0] / low[2] > 2 * (high[0] / high[2]));
});

void test('looking up, the sky has one color from every side', () => {
  const sky = new ClearSky(AIR, 35);
  const [toSun, fromSun] = [sky.toward(0, UP), sky.toward(Math.PI, UP)];
  for (const [channel, light] of toSun.entries()) {
    near(light, fromSun[channel] ?? 0, 1e-9);
  }
});

void test('a sun at or below the horizon is refused', () => {
  for (const deg of [0, -10, 91, Number.NaN]) {
    assert.throws(() => new ClearSky(AIR, deg), RangeError);
  }
});
