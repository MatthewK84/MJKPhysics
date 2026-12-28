/** What air.spec.ts has the bench measure. */
import type { FogName } from '../../src/sky/fog.ts';

/** Black cards at these distances in meters, seen level from `eyeM` above the start. */
export interface AirCase {
  readonly hour: number;
  readonly fog: FogName;
  readonly eyeM: number;
  /** Which way the camera looks, in degrees from north toward east. */
  readonly azimuthDeg: number;
  readonly distancesM: readonly number[];
}

const FAR = [1000, 3000, 10_000, 30_000];
const NEAR = [30, 100, 300, 1000];

export const AIR_CASES: readonly AirCase[] = [
  { hour: 12, fog: 'none', eyeM: 2, azimuthDeg: 0, distancesM: FAR },
  { hour: 15.5, fog: 'none', eyeM: 2, azimuthDeg: 340, distancesM: FAR },
  { hour: 17.5, fog: 'none', eyeM: 300, azimuthDeg: 90, distancesM: FAR },
  { hour: 12, fog: 'fog', eyeM: 2, azimuthDeg: 0, distancesM: NEAR },
  { hour: 12, fog: 'mist', eyeM: 30, azimuthDeg: 90, distancesM: NEAR },
];
