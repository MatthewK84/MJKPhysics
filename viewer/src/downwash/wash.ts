/**
 * The air that rotors drive over the ground, from the thrust alone (#63, #67).
 *
 * A rotor's thrust is the momentum it gives the air each second, Eq. (WASH-1). The jet below the rotors
 * keeps that momentum. Where it meets the ground it spreads to all sides, slower the farther it gets,
 * Eq. (WASH-3). All rotors together count as one jet.
 */

/** A place on the map, or a velocity over it. */
export type MapVector = readonly [north: number, east: number];

/** What drives the air down. */
export interface Rotors {
  /** The middle of the rotors. */
  readonly at: MapVector;
  /** Above the ground, in meters. */
  readonly heightM: number;
  /** The part of their thrust that pushes air straight down, in newtons. */
  readonly pushN: number;
  /** The area of all their disks, in square meters. */
  readonly areaM2: number;
  /** The wind as the aircraft feels it: that over the ground less its own velocity. */
  readonly pastMS: MapVector;
}

/** The air along the ground, all of it away from one place. */
export interface Wash {
  readonly at: MapVector;
  /** Where it is fastest, in meters from there. */
  readonly peakM: number;
  /** Its speed there, in m/s. */
  readonly peakMS: number;
}

export const NO_WASH: Wash = { at: [0, 0], peakM: 1, peakMS: 0 };

/** Air at sea level, in kg/m³. */
const DENSITY = 1.225;
/** How far the middle of a free jet has slowed: speed × distance / √(momentum per second and density). */
const FREE_JET = 7.1;
/** M. Poreh, Y. G. Tsuei and J. E. Cermak, "Investigation of a Turbulent Radial Wall Jet" (1967). */
export const WALL_JET = { factor: 1.32, power: 1.1 } as const;
/** The air is fastest this many radii of a low rotor from below it, and this share of its height for a high one. */
const PEAK = { radii: 1.75, heights: 0.25 } as const;
/** Lower than this the rotors stand on the ground, in meters. */
const LOWEST_M = 0.05;

/** The speed of the air through a hovering rotor, in m/s: Eq. (WASH-1). */
export function inducedMS(pushN: number, areaM2: number): number {
  return Math.sqrt(Math.max(pushN, 0) / (2 * DENSITY * areaM2));
}

/** The air along the ground below `rotors`. */
export function washOf({ at, heightM, pushN, areaM2, pastMS }: Rotors): Wash {
  if (!(pushN > 0 && areaM2 > 0)) {
    return NO_WASH;
  }
  const height = Math.max(heightM, LOWEST_M);
  const momentum = Math.sqrt(pushN / DENSITY);
  const fastest = 2 * inducedMS(pushN, areaM2);
  // The jet keeps its speed over `core` and then slows as a free jet does: Eq. (WASH-2).
  const core = (FREE_JET * momentum) / fastest;
  const fallS = (height + height ** 2 / (2 * core)) / fastest;
  const drift: MapVector = [pastMS[0] * fallS, pastMS[1] * fallS];
  const upright = height / Math.hypot(height, ...drift);
  const radius = Math.sqrt(areaM2 / Math.PI);
  const peakM = Math.max(PEAK.radii * radius, PEAK.heights * height);
  const { factor, power } = WALL_JET;
  const peakMS = ((factor * momentum) / height) * (peakM / height) ** -power * upright;
  return { at: [at[0] + drift[0], at[1] + drift[1]], peakM, peakMS };
}

/** The speed of `wash` at `awayM` from its middle, in m/s. */
export function washSpeed({ peakM, peakMS }: Wash, awayM: number): number {
  const share = awayM / peakM;
  return peakMS * (share < 1 ? share : share ** -WALL_JET.power);
}
