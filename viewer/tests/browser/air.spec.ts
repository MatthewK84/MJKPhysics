/** The haze and the fog as drawn, against sums piece by piece (#64). */
import { expect, test } from '@playwright/test';

import { sunAt } from '../../src/light/time-of-day.ts';
import { LOST_AT_GROUND } from '../../src/sky/air.ts';
import { Air, ClearSky, TOP_KLX } from '../../src/sky/clear-sky.ts';
import { colorOf } from '../../src/sky/color.ts';
import type { Rgb } from '../../src/sky/color.ts';
import { FOG_HEIGHT_M, fogLost } from '../../src/sky/fog.ts';
import { alongLevel } from '../unit/air-sum.ts';
import { AIR_CASES } from './air-cases.ts';
import type { AirCase } from './air-cases.ts';
import type { AirLight } from './bench/results.ts';
import { measured } from './measured.ts';

const AIR = new Air();
const DEGREE = Math.PI / 180;
/** How much the drops send on ahead, as `src/sky/fog-light.ts` has it. */
const FORWARD = 0.6;
/** A step of the picture's 256 levels, in kcd/m². */
const STEP_KCD = 16 / 255;
/** The picture may be off by this share, and a step. */
const SHARE = 0.03;

/** The light of endless fog, turned from the sun by an angle of cosine `turn`. */
function fogToward({ sunKlx, skyKlx, groundKlx }: ClearSky, turn: number): Rgb {
  const g = FORWARD;
  const share =
    ((3 / (8 * Math.PI)) * (1 - g * g) * (1 + turn * turn)) /
    ((2 + g * g) * (1 + g * g - 2 * g * turn) ** 1.5);
  return colorOf(
    (part) => sunKlx[part] * share + (skyKlx[part] + 0.2 * groundKlx[part]) / (2 * Math.PI),
  );
}

/** What Eq. (SKY-4) gives for clear air, with the horizon as seen from the ground. */
function byFormula({ hour, eyeM, azimuthDeg, distancesM }: AirCase): readonly Rgb[] {
  const sun = sunAt(hour);
  const around = Math.acos(Math.cos((azimuthDeg - sun.azimuthDeg) * DEGREE));
  const horizon = new ClearSky(AIR, sun.altitudeDeg).toward(around, 0);
  const { air, airHeightKm, haze, hazeHeightKm } = LOST_AT_GROUND;
  const [byAir, byHaze] = [airHeightKm, hazeHeightKm].map((km) => Math.exp(-eyeM / 1000 / km));
  return distancesM.map((distanceM) =>
    colorOf((part) => {
      const lost = air[part] * (byAir ?? NaN) + haze[part] * (byHaze ?? NaN);
      return horizon[part] * (1 - Math.exp((-lost * distanceM) / 1000));
    }),
  );
}

/** The light that adds up along the way to each card. */
function summed({ hour, fog, eyeM, azimuthDeg, distancesM }: AirCase): readonly Rgb[] {
  const sun = sunAt(hour);
  const sky = new ClearSky(AIR, sun.altitudeDeg);
  const altitude = sun.altitudeDeg * DEGREE;
  const turn = Math.cos(altitude) * Math.cos((azimuthDeg - sun.azimuthDeg) * DEGREE);
  const along = {
    lost: fogLost(fog) * 1000,
    heightKm: FOG_HEIGHT_M / 1000,
    light: fogToward(sky, turn),
  };
  return distancesM.map((distanceM) => {
    const line = { sunUp: Math.sin(altitude), turn, eyeKm: eyeM / 1000, wayKm: distanceM / 1000 };
    return alongLevel(AIR, line, TOP_KLX, along).light;
  });
}

test('the air before a black card is as bright as what adds up along the way', async ({ page }) => {
  const lights = (await measured(page, '', 'air')) as readonly AirLight[];
  expect(lights).toHaveLength(AIR_CASES.length);
  for (const [index, one] of AIR_CASES.entries()) {
    // High up the formula itself is off, by what tests/unit/haze.test.ts allows.
    const expected = one.eyeM > 100 ? byFormula(one) : summed(one);
    const light = lights[index];
    for (const [place, sum] of expected.entries()) {
      const seen = [light?.red[place], light?.green[place], light?.blue[place]];
      for (const [channel, value] of sum.entries()) {
        const off = Math.abs((seen[channel] ?? NaN) - value);
        expect(off, `${JSON.stringify(one)}, card ${String(place)}`).toBeLessThan(
          SHARE * value + STEP_KCD,
        );
      }
    }
  }
});
