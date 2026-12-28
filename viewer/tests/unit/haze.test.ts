/** What the air puts between the camera and the ground, against sums piece by piece (#64). */
import assert from 'node:assert/strict';
import { test } from 'node:test';

import { LOST_AT_GROUND } from '../../src/sky/air.ts';
import { Air, ClearSky, TOP_KLX } from '../../src/sky/clear-sky.ts';
import { colorOf } from '../../src/sky/color.ts';
import type { Channel } from '../../src/sky/color.ts';
import { FOG_HEIGHT_M, fogCalled, fogLost, fogUnder } from '../../src/sky/fog.ts';
import { alongLevel } from './air-sum.ts';

const AIR = new Air();
const CHANNELS: readonly Channel[] = [0, 1, 2];

interface Seen {
  readonly sunDeg: number;
  readonly eyeKm: number;
  readonly within: number;
}

/** The largest share by which Eq. (SKY-4) differs from the sum, in all directions and distances. */
function worstShare({ sunDeg, eyeKm }: Seen): number {
  const sky = new ClearSky(AIR, sunDeg);
  const sun = (sunDeg * Math.PI) / 180;
  const { air, airHeightKm, haze, hazeHeightKm } = LOST_AT_GROUND;
  const lost = colorOf(
    (channel) =>
      air[channel] * Math.exp(-eyeKm / airHeightKm) +
      haze[channel] * Math.exp(-eyeKm / hazeHeightKm),
  );
  const shares = [20, 60, 90, 180].flatMap((deg) => {
    const around = (deg * Math.PI) / 180;
    const turn = Math.cos(sun) * Math.cos(around);
    const horizon = sky.toward(around, 0);
    return [1, 3, 10, 30].flatMap((wayKm) => {
      const { light } = alongLevel(AIR, { sunUp: Math.sin(sun), turn, eyeKm, wayKm }, TOP_KLX);
      return CHANNELS.map(
        (channel) => (horizon[channel] * (1 - Math.exp(-lost[channel] * wayKm))) / light[channel],
      );
    });
  });
  return Math.max(...shares.map((share) => Math.abs(share - 1)));
}

void test('the light of the air before distant ground is what adds up along the way', () => {
  const cases: readonly Seen[] = [
    { sunDeg: 60, eyeKm: 0.002, within: 0.01 },
    { sunDeg: 35, eyeKm: 0.002, within: 0.01 },
    { sunDeg: 10, eyeKm: 0.002, within: 0.025 },
    { sunDeg: 2, eyeKm: 0.002, within: 0.18 },
    // Seen from higher up, the horizon is darker in the formula than it is: it is the one at the ground.
    { sunDeg: 35, eyeKm: 0.3, within: 0.16 },
    { sunDeg: 10, eyeKm: 0.3, within: 0.25 },
    { sunDeg: 2, eyeKm: 0.3, within: 0.33 },
  ];
  for (const seen of cases) {
    const worst = worstShare(seen);
    assert.ok(worst < seen.within, `${JSON.stringify(seen)}: ${worst.toFixed(3)}`);
  }
});

void test('fog hides all but 2% of the contrast at the distance one sees in it', () => {
  assert.equal(fogLost('none'), 0);
  assert.ok(Math.abs(Math.exp(-300 * fogLost('fog')) - 0.02) < 1e-12);
  assert.ok(Math.abs(Math.exp(-1500 * fogLost('mist')) - 0.02) < 1e-12);
  assert.equal(fogCalled('mist'), 'mist');
  assert.throws(() => fogCalled('smog'), /none, mist, fog/);
});

void test('the fog under a height is the sum of what lies there', () => {
  const pieces = 10_000;
  for (const heightM of [3, 15, 200]) {
    let sum = 0;
    for (let piece = 0; piece < pieces; piece += 1) {
      const at = ((piece + 0.5) * heightM) / pieces;
      sum += (Math.exp(-at / FOG_HEIGHT_M) * heightM) / pieces;
    }
    assert.ok(Math.abs(fogUnder(heightM) - sum) < 1e-4);
  }
  // Below the start it is as dense as there, so that a valley isn't filled with a wall of it.
  assert.equal(fogUnder(-40), -40);
});
