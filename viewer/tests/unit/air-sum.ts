/**
 * The light that air, haze and fog send to the eye along a level line of sight, added up piece by piece.
 * `src/sky/between.ts` has a formula for it instead.
 */
import { densityAt, lost } from '../../src/sky/air.ts';
import type { Air } from '../../src/sky/clear-sky.ts';
import { colorOf } from '../../src/sky/color.ts';
import type { Rgb } from '../../src/sky/color.ts';
import { turnedOnce } from '../../src/sky/ray.ts';

const PIECES = 2000;
const GROUND_KM = 6360;

/** Fog as `src/sky/fog.ts` has it, in 1/km and km, and how brightly it is lit from the line's direction. */
export interface FogAlong {
  readonly lost: number;
  readonly heightKm: number;
  readonly light: Rgb;
}

export interface Line {
  readonly sunUp: number;
  /** The cosine of the angle between the line and the sun. */
  readonly turn: number;
  readonly eyeKm: number;
  readonly wayKm: number;
}

/** The light in kcd/m², and the share of the light from behind that is left. */
export function alongLevel(
  air: Air,
  line: Line,
  topKlx: Rgb,
  fog?: FogAlong,
): { readonly light: Rgb; readonly left: Rgb } {
  const { sunUp, turn, eyeKm, wayKm } = line;
  const once = turnedOnce(air.sun, turn);
  const lengthKm = wayKm / PIECES;
  const [light, left]: [number[], number[]] = [
    [0, 0, 0],
    [1, 1, 1],
  ];
  for (let index = 0; index < PIECES; index += 1) {
    const awayKm = (index + 0.5) * lengthKm;
    // The Earth curves away under a level line.
    const heightKm = eyeKm + awayKm ** 2 / (2 * GROUND_KM);
    const piece = { heightKm, sunUp, lengthKm, density: densityAt(heightKm) };
    const fogLost = fog === undefined ? 0 : fog.lost * Math.exp(-eyeKm / fog.heightKm);
    for (const channel of [0, 1, 2] as const) {
      const sent = once(piece, channel) + air.glow.source(piece, channel);
      const byFog = fogLost * (fog?.light[channel] ?? 0);
      light[channel] =
        (light[channel] ?? 0) + (left[channel] ?? 0) * (sent * topKlx[channel] + byFog) * lengthKm;
      left[channel] =
        (left[channel] ?? 0) * Math.exp(-(lost(piece.density, channel) + fogLost) * lengthKm);
    }
  }
  return {
    light: colorOf((channel) => light[channel] ?? 0),
    left: colorOf((channel) => left[channel] ?? 0),
  };
}
