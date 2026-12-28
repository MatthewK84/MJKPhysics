/**
 * What the air along the ground raises: dust from soil, and spray from water (#67).
 *
 * Every tenth of a second the wash throws up a ring of it. Where each part of a ring is later follows from
 * its age alone, so that a moment of a flight looks the same however one gets to it. `raised-nodes.ts` has
 * the same formulas for the graphics card.
 */
import type { MapVector, Wash } from './wash.ts';
import { WALL_JET, washSpeed } from './wash.ts';

/** What is raised, and how it is carried. */
export interface Raised {
  /** How much light a kilogram of it stops, in square meters. */
  readonly stopsM2: number;
  /** How long it stays up, in seconds: after that 37% is left. */
  readonly staysS: number;
}

/** Dust stops 0.5 m² for each gram, as mineral dust in the air does. */
export const DUST: Raised = { stopsM2: 500, staysS: 2.5 };
/** Drops 0.05 mm wide: 3 / (width × density of water), and they fall 0.08 m/s. */
export const SPRAY: Raised = { stopsM2: 60, staysS: 1.5 };

/** Air at sea level, in kg/m³, and gravity in m/s². */
export const DENSITY = 1.225;
export const GRAVITY = 9.81;

/**
 * Dust comes from soil that the air shears faster than `leastMS`. `sheared` is the friction velocity over
 * the jet's speed, by the logarithmic law for air that is fastest 3 cm above soil with a roughness of 0.2 mm; `perMeter` is the dust that goes up over the sand that jumps along, the most that is usual.
 */
export const SOIL = { sheared: 0.08, leastMS: 0.25, factor: 2.61, perMeter: 0.01 } as const;
/** Air breaks up still water from this speed on: Kelvin and Helmholtz, Eq. (DUST-3). The share is by eye. */
export const WATER = { leastMS: 6.6, share: 3e-3 } as const;

/** What air of `speedMS` raises from bare soil, in kg/(m² s): Eqs. (DUST-1) and (DUST-2). */
export function dustRate(speedMS: number): number {
  const sheared = SOIL.sheared * speedMS;
  if (sheared <= SOIL.leastMS) {
    return 0;
  }
  const least = SOIL.leastMS / sheared;
  const jumping =
    ((SOIL.factor * DENSITY) / GRAVITY) * sheared ** 3 * (1 - least) * (1 + least) ** 2;
  return SOIL.perMeter * jumping;
}

/** What air of `speedMS` raises from water, in kg/(m² s): Eq. (DUST-4). */
export function sprayRate(speedMS: number): number {
  const { leastMS, share } = WATER;
  return (share * DENSITY * Math.max(speedMS ** 2 - leastMS ** 2, 0)) / leastMS;
}

/** A ring reaches from where the air is fastest to at most this many times as far out. */
export const WIDEST = 4;

/** Where the air of `wash` gets too slow to raise anything, over the place where it is fastest. */
export function ringEnd({ peakMS }: Wash): number {
  const least = Math.min(SOIL.leastMS / SOIL.sheared, WATER.leastMS);
  return Math.min((peakMS / least) ** (1 / WALL_JET.power), WIDEST);
}

/** Whether `wash` raises anything at all. */
export function raises(wash: Wash): boolean {
  return ringEnd(wash) > 1;
}

/** How far out something is that began at `fromM` and went with the `share` of the wash's speed: Eq. (DUST-5). */
export function outM({ peakM, peakMS }: Wash, fromM: number, share: number, ageS: number): number {
  const power = WALL_JET.power + 1;
  return (fromM ** power + power * share * peakMS * peakM ** WALL_JET.power * ageS) ** (1 / power);
}

/** A ring that is thrown up at a moment. */
export interface Ring {
  /** Which it is, counted from the start of the flight. */
  readonly number: number;
  readonly ageS: number;
  readonly wash: Wash;
  /** The wind that carries it away. */
  readonly windMS: MapVector;
}

/** From one ring to the next, and how long each is drawn, in seconds. */
export const EVERY_S = 0.1;
export const LASTS_S = 4;
export const MOST_RINGS = Math.round(LASTS_S / EVERY_S);

/** The rings that can be seen at `timeS`, oldest first. `washAt` gives the wash and the wind at a moment before. */
export function ringsAt(
  timeS: number,
  washAt: (timeS: number) => Pick<Ring, 'wash' | 'windMS'> | undefined,
): readonly Ring[] {
  const last = Math.floor(timeS / EVERY_S + 1e-9);
  const first = Math.max(last - MOST_RINGS + 1, 0);
  return Array.from({ length: Math.max(last - first + 1, 0) }, (_, index) => first + index).flatMap(
    (number) => {
      const air = washAt(number * EVERY_S);
      const isSeen = air !== undefined && raises(air.wash);
      return isSeen ? [{ number, ageS: Math.max(timeS - number * EVERY_S, 0), ...air }] : [];
    },
  );
}

/** What a second of `wash` raises over ground that all is soil, or all water, in kg/s. */
export function raisedKgS(wash: Wash, rate: (speedMS: number) => number): number {
  const steps = 400;
  const wide = (Math.max(ringEnd(wash) - 1, 0) * wash.peakM) / steps;
  return Array.from({ length: steps }, (_, step) => {
    const awayM = wash.peakM + (step + 0.5) * wide;
    return 2 * Math.PI * awayM * wide * rate(washSpeed(wash, awayM));
  }).reduce((sum, part) => sum + part, 0);
}
