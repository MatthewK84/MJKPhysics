/** The light that air sends toward an eye along one line of sight. */
import {
  airPhase,
  densityAt,
  GROUND_KM,
  hazePhase,
  lost,
  scattered,
  toGround,
  toTop,
} from './air.ts';
import type { Density } from './air.ts';
import { colorOf } from './color.ts';
import type { Channel, Rgb } from './color.ts';
import type { SunThroughAir } from './sunlight.ts';

/** The share of light that the ground sends back: between grass and concrete. */
export const GROUND_ALBEDO = 0.2;
/** Where in each piece its light is taken. Of 0.3, 0.4 and 0.5 this comes closest to many fine pieces. */
const WITHIN_STEP = 0.4;

/** A line of sight. Sines are of angles above level; `turn` is the cosine of the angle to the sun. */
export interface Ray {
  readonly heightKm: number;
  readonly up: number;
  readonly sunUp: number;
  readonly turn: number;
}

/** A piece of a ray. */
interface Piece {
  readonly heightKm: number;
  readonly sunUp: number;
  readonly lengthKm: number;
  readonly density: Density;
}

/** Cuts `ray` into `count` pieces, short near the eye where the air is dense, up to the end of the air. */
export function piecesOf(ray: Ray, count: number): readonly Piece[] {
  const { heightKm, up, sunUp, turn } = ray;
  const wholeKm = toGround(heightKm, up) ?? toTop(heightKm, up);
  const middle = GROUND_KM + heightKm;
  return Array.from({ length: count }, (_, piece) => {
    const startKm = wholeKm * (piece / count) ** 2;
    const lengthKm = wholeKm * ((piece + 1) / count) ** 2 - startKm;
    const awayKm = startKm + WITHIN_STEP * lengthKm;
    const there = Math.sqrt(middle * middle + awayKm * awayKm + 2 * middle * up * awayKm);
    const at = Math.max(0, there - GROUND_KM);
    return {
      heightKm: at,
      sunUp: (middle * sunUp + awayKm * turn) / there,
      lengthKm,
      density: densityAt(at),
    };
  });
}

/** How much light a place sends along the ray, per kilometer, for sunlight of 1 above the air. */
export type Source = (piece: Piece, channel: Channel) => number;

/** Adds up what `source` sends to the eye, dimmed by the air in between, and what light is left. */
export function gathered(
  pieces: readonly Piece[],
  channel: Channel,
  source: Source,
): { readonly light: number; readonly left: number } {
  let light = 0;
  let left = 1;
  for (const piece of pieces) {
    const loss = lost(piece.density, channel);
    const kept = Math.exp(-loss * piece.lengthKm);
    light += (left * source(piece, channel) * (1 - kept)) / loss;
    left *= kept;
  }
  return { light, left };
}

/** The sunlight that the ground at the end of `ray` sends back; none if the ray misses the ground. */
export function groundLight(ray: Ray, sun: SunThroughAir): Rgb {
  const { heightKm, up, sunUp, turn } = ray;
  const awayKm = toGround(heightKm, up);
  if (awayKm === undefined) {
    return [0, 0, 0];
  }
  const high = ((GROUND_KM + heightKm) * sunUp + awayKm * turn) / GROUND_KM;
  const share = (Math.max(0, high) * GROUND_ALBEDO) / Math.PI;
  return colorOf((channel) => share * sun.at(0, high, channel));
}

/** The sunlight that air and haze turn toward the eye at a piece of a ray, once. */
export function turnedOnce(sun: SunThroughAir, turn: number): Source {
  const [byAir, byHaze] = [airPhase(turn), hazePhase(turn)];
  return ({ heightKm, sunUp, density }, channel) => {
    const { air, haze } = scattered(density, channel);
    return sun.at(heightKm, sunUp, channel) * (air * byAir + haze * byHaze);
  };
}
