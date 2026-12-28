/** Where the sun is at a time of day, and how a photographer would set the camera for it (#64). */
import type { Rgb } from '../sky/color.ts';
import { luminance } from '../sky/color.ts';
import type { CameraSettings } from './camera.ts';

/** Where the sun stands. */
export interface SunPlace {
  /** Its height above the horizon, in degrees. */
  readonly altitudeDeg: number;
  /** Its direction, in degrees from north toward east. */
  readonly azimuthDeg: number;
}

const DEGREE = Math.PI / 180;
/** The latitude of Boulder, Colorado, whose hills are around the flights, in degrees. */
const LATITUDE_DEG = 40;
/** How far north of the equator the sun is overhead, in degrees: as on April 16. */
const DECLINATION_DEG = 10;
/** The Earth turns this far in an hour, in degrees. */
const TURN_DEG = 15;
const NOON = 12;

/** The first and the last time to choose, in hours: the sun is a little over 1° high. */
export const HOURS = { first: 5.75, last: 18.25, step: 0.25 } as const;

/** Times that have a name. */
const NAMED: ReadonlyMap<string, number> = new Map([
  ['noon', NOON],
  ['afternoon', 15.5],
  ['evening', 17.5],
  ['sunset', HOURS.last],
]);

/** The sun at `hour` of solar time, in which it is highest at 12: Eqs. (LIGHT-6) and (LIGHT-7). */
export function sunAt(hour: number): SunPlace {
  const [latitude, declination] = [LATITUDE_DEG * DEGREE, DECLINATION_DEG * DEGREE];
  const turned = (hour - NOON) * TURN_DEG * DEGREE;
  const up =
    Math.sin(latitude) * Math.sin(declination) +
    Math.cos(latitude) * Math.cos(declination) * Math.cos(turned);
  const north =
    Math.cos(latitude) * Math.sin(declination) -
    Math.sin(latitude) * Math.cos(declination) * Math.cos(turned);
  const west = Math.cos(declination) * Math.sin(turned);
  return {
    altitudeDeg: Math.asin(up) / DEGREE,
    azimuthDeg: (Math.atan2(-west, north) / DEGREE + 360) % 360,
  };
}

/** The hour that `text` names or writes, such as `evening` or `17:45`. */
export function hourOf(text: string): number {
  const [hours, minutes] = (/^(\d{1,2}):([0-5]\d)$/.exec(text)?.slice(1) ?? []).map(Number);
  const written = hours === undefined || minutes === undefined ? undefined : hours + minutes / 60;
  const hour = NAMED.get(text) ?? written;
  if (hour === undefined || !(hour >= HOURS.first && hour <= HOURS.last)) {
    const names = [...NAMED.keys()].join(', ');
    const range = `${clock(HOURS.first)} to ${clock(HOURS.last)}`;
    throw new Error(`"light" must be ${names}, or a time from ${range}, not "${text}"`);
  }
  return hour;
}

/** `hour` as on a clock. */
export function clock(hour: number): string {
  const minutes = Math.round(hour * 60);
  const [whole, rest] = [Math.floor(minutes / 60), minutes % 60];
  return `${String(whole).padStart(2, '0')}:${String(rest).padStart(2, '0')}`;
}

/** The shutter time for video of things that move, in seconds. */
const SHUTTER_S = 1 / 125;
/** The f-number squared for each kilolux on level ground, at ISO 100. A gray card comes out gray. */
const SQUARED_PER_KLX = 1.62;
/** The widest opening. A wider one would blur more; with less light the sensitivity rises instead. */
const WIDEST = 4;

/** The settings for a camera out in light that casts `groundKlx` on level ground. */
export function cameraFor(groundKlx: Rgb): CameraSettings {
  const wanted = SQUARED_PER_KLX * luminance(groundKlx);
  const aperture = Math.max(WIDEST, Math.sqrt(wanted));
  return { aperture, shutterS: SHUTTER_S, iso: (100 * aperture ** 2) / wanted };
}
