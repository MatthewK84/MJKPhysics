/**
 * What the air of a clear day is made of, and the way of light through it (#64).
 *
 * The numbers for air and ozone are those of S. Hillaire, "A scalable and production ready sky and
 * atmosphere rendering technique" (2020), Table 1. The haze is the viewer's own: enough for the sunlight of
 * the standard clear sky. The book's page about the sky compares the two. Lengths are in kilometers.
 */
import { colorOf } from './color.ts';
import type { Channel, Rgb } from './color.ts';

/** From the middle of the Earth to the ground. */
export const GROUND_KM = 6360;
/** How high the air reaches. */
export const TOP_KM = 100;

/** What air scatters at the ground, per kilometer, and the height at which there is 1/e of it. */
const AIR = { scattered: [5.802e-3, 13.558e-3, 33.1e-3], heightKm: 8 } as const;
/** What ozone swallows where it is densest, per kilometer, and where that is. */
const OZONE = { lost: [0.65e-3, 1.881e-3, 0.085e-3], heightKm: 25, halfKm: 15 } as const;
/**
 * Haze at the ground takes `lost` of green light per kilometer, and scatters the share `scattered` of it.
 * Fine drops scatter short waves more: by the power `bluer` of the wavelength.
 */
const HAZE = { lost: 0.1, scattered: 0.92, bluer: 1.3, forward: 0.8, heightKm: 1.2 } as const;
/** The wavelengths that stand for red, green and blue, in nanometers. */
const WAVES_NM = [680, 550, 440] as const;

const HAZE_LOST: Rgb = colorOf(
  (channel) => HAZE.lost * (WAVES_NM[channel] / WAVES_NM[1]) ** -HAZE.bluer,
);

/** How much there is at a height, relative to where there is the most. */
export interface Density {
  readonly air: number;
  readonly haze: number;
  readonly ozone: number;
}

/** What there is at `heightKm`. */
export function densityAt(heightKm: number): Density {
  return {
    air: Math.exp(-heightKm / AIR.heightKm),
    haze: Math.exp(-heightKm / HAZE.heightKm),
    ozone: Math.max(0, 1 - Math.abs(heightKm - OZONE.heightKm) / OZONE.halfKm),
  };
}

/** The light that `density` takes out of a ray, per kilometer. */
export function lost({ air, haze, ozone }: Density, channel: Channel): number {
  return AIR.scattered[channel] * air + HAZE_LOST[channel] * haze + OZONE.lost[channel] * ozone;
}

/** What a kilometer of air and of haze at the ground take from each color. */
export const LOST_AT_GROUND = {
  air: AIR.scattered,
  airHeightKm: AIR.heightKm,
  haze: HAZE_LOST,
  hazeHeightKm: HAZE.heightKm,
} as const;

/** The part of it that goes on in other directions, by air and by haze. */
export function scattered(
  { air, haze }: Density,
  channel: Channel,
): { readonly air: number; readonly haze: number } {
  return {
    air: AIR.scattered[channel] * air,
    haze: HAZE_LOST[channel] * HAZE.scattered * haze,
  };
}

/** The share of light that air turns by an angle of cosine `turn`, for each steradian: Eq. (SKY-2). */
export function airPhase(turn: number): number {
  return (3 / (16 * Math.PI)) * (1 + turn * turn);
}

/** The same for haze, which mostly sends light on ahead (Cornette and Shanks). */
export function hazePhase(turn: number): number {
  const g = HAZE.forward;
  const shape =
    ((1 - g * g) * (1 + turn * turn)) / ((2 + g * g) * (1 + g * g - 2 * g * turn) ** 1.5);
  return (3 / (8 * Math.PI)) * shape;
}

/**
 * How far it is to the top of the air from `heightKm`, in a direction whose sine above level is `up`. The
 * sine times the distance to the Earth's middle is how much of that lies along the ray.
 */
export function toTop(heightKm: number, up: number): number {
  const middle = GROUND_KM + heightKm;
  const along = middle * up;
  const rim = GROUND_KM + TOP_KM;
  return Math.sqrt(Math.max(0, along * along + rim * rim - middle * middle)) - along;
}

/** How far it is to the ground; none if the ray misses it. */
export function toGround(heightKm: number, up: number): number | undefined {
  const middle = GROUND_KM + heightKm;
  const along = middle * up;
  const inside = along * along + GROUND_KM * GROUND_KM - middle * middle;
  return up < 0 && inside >= 0 ? -along - Math.sqrt(inside) : undefined;
}

/** The height at the distance `awayKm` along such a ray. */
export function heightAfter(heightKm: number, up: number, awayKm: number): number {
  const middle = GROUND_KM + heightKm;
  return Math.sqrt(middle * middle + awayKm * awayKm + 2 * middle * up * awayKm) - GROUND_KM;
}
