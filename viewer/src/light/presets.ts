/** The times of day to choose from. Scenario files have no date or place, so these are fixed. */
import type { CameraSettings } from './camera.ts';

/** Where the sun is, and the camera settings a photographer would use for it. */
export interface Daylight {
  /** The sun's height above the horizon, in degrees. */
  readonly altitudeDeg: number;
  /** The sun's direction, in degrees from north toward east. */
  readonly azimuthDeg: number;
  readonly camera: CameraSettings;
}

const PRESETS: ReadonlyMap<string, Daylight> = new Map<string, Daylight>([
  [
    'noon',
    { altitudeDeg: 60, azimuthDeg: 180, camera: { aperture: 16, shutterS: 1 / 125, iso: 100 } },
  ],
  [
    'afternoon',
    { altitudeDeg: 35, azimuthDeg: 225, camera: { aperture: 11, shutterS: 1 / 125, iso: 100 } },
  ],
  [
    'evening',
    { altitudeDeg: 10, azimuthDeg: 250, camera: { aperture: 5.6, shutterS: 1 / 125, iso: 100 } },
  ],
]);

/** The daylight called `name`. */
export function daylightCalled(name: string): Daylight {
  const daylight = PRESETS.get(name);
  if (daylight === undefined) {
    const names = [...PRESETS.keys()].join(', ');
    throw new Error(`There is no light called "${name}". Choose one of: ${names}.`);
  }
  return daylight;
}
