/**
 * The air near the ground at one moment of a flight: what moves the plants (#63).
 *
 * A gust of the engine has a time at which the aircraft meets it, and no place. Here it is carried over
 * the ground by the steady wind: upwind of the aircraft it has come sooner, downwind it comes later.
 */
import type { MapVector, Wash } from '../downwash/wash.ts';
import { NO_WASH, washSpeed } from '../downwash/wash.ts';

/** A gust that rises as 1 − cos over a length of air: the engine's Eqs. (WIND-18) and (WIND-19). */
export interface Gust {
  /** When the aircraft meets it, in seconds. */
  readonly startS: number;
  /** At its peak, in m/s. */
  readonly peakMS: MapVector;
  /** From its start to its peak, in meters. */
  readonly lengthM: number;
  /** Whether it falls again after its peak. */
  readonly falls: boolean;
}

/** The wind of a scenario. */
export interface Wind {
  /** Steady, 2 m above the ground, in m/s. */
  readonly steadyMS: MapVector;
  readonly gusts: readonly Gust[];
}

export const STILL_AIR: Wind = { steadyMS: [0, 0], gusts: [] };

/** A gust and how much of it the aircraft has crossed, in meters: less than 0 before it. */
export interface PassingGust extends Gust {
  readonly crossedM: number;
}

/** The air near the ground at a moment. */
export interface Flow {
  readonly timeS: number;
  readonly steadyMS: MapVector;
  readonly gusts: readonly PassingGust[];
  /** The way the wind carries a gust: a direction of length 1. */
  readonly along: MapVector;
  /** Where the aircraft is. */
  readonly at: MapVector;
  readonly wash: Wash;
}

export const STILL: Flow = {
  timeS: 0,
  steadyMS: [0, 0],
  gusts: [],
  along: [1, 0],
  at: [0, 0],
  wash: NO_WASH,
};

/** The most gusts that are drawn: as many as the engine tells of. */
export const MOST_GUSTS = 4;
/** The slowest that the engine has a gust pass, in m/s. */
const SLOWEST_MS = 1;

/** The share of its peak that a gust has after `crossedM` of its air. */
export function gustShare({ lengthM, falls }: Gust, crossedM: number): number {
  const lengths = Math.min(Math.max(crossedM / lengthM, 0), falls ? 2 : 1);
  return (1 - Math.cos(Math.PI * lengths)) / 2;
}

/** The direction of the first of `vectors` that has one; north if none has. */
function direction(vectors: readonly MapVector[]): MapVector {
  for (const [north, east] of vectors) {
    const length = Math.hypot(north, east);
    if (length > 0) {
      return [north / length, east / length];
    }
  }
  return [1, 0];
}

/** What the engine tells of the air at a moment. */
export interface AirNow {
  readonly timeS: number;
  /** Where the aircraft is. */
  readonly at: MapVector;
  /** The air it has crossed of each gust, in meters; NaN for gusts there are not. */
  readonly crossedM: readonly number[];
}

/** The air near the ground in `wind`, with `wash` under the aircraft. */
export function flowOf(wind: Wind, { timeS, at, crossedM }: AirNow, wash: Wash): Flow {
  const { steadyMS, gusts } = wind;
  const speed = Math.max(Math.hypot(...steadyMS), SLOWEST_MS);
  const passing = gusts.slice(0, MOST_GUSTS).map((gust, index) => {
    const crossed = crossedM[index] ?? 0;
    const untilM = (gust.startS - timeS) * speed;
    return { ...gust, crossedM: untilM > 0 ? -untilM : crossed };
  });
  const along = direction([steadyMS, ...gusts.map(({ peakMS }) => peakMS)]);
  return { timeS, steadyMS, gusts: passing, along, at, wash };
}

/** The air at a place on the map, in m/s, without its unevenness. The graphics card has the same in `flow-nodes.ts`. */
export function airAt({ steadyMS, gusts, along, at, wash }: Flow, place: MapVector): MapVector {
  const beyondM = (place[0] - at[0]) * along[0] + (place[1] - at[1]) * along[1];
  let [north, east] = steadyMS;
  for (const gust of gusts) {
    const share = gustShare(gust, gust.crossedM - beyondM);
    north += gust.peakMS[0] * share;
    east += gust.peakMS[1] * share;
  }
  const from: MapVector = [place[0] - wash.at[0], place[1] - wash.at[1]];
  const awayM = Math.hypot(...from);
  if (awayM > 0) {
    const speed = washSpeed(wash, awayM);
    north += (from[0] / awayM) * speed;
    east += (from[1] / awayM) * speed;
  }
  return [north, east];
}
