/**
 * How bright the sun and a clear sky are, by the sun's height: the "very clear" standard sky (type
 * V.4) of Kittler, Perez and Darula (1998). The book's Daylight page gives the source and checks.
 *
 * Illuminance is in kilolux and luminance in kilocandela per square meter throughout the scene. In
 * lux, sunlit white would come near the largest number that the renderer's 16-bit floats hold.
 */

/** Illuminance from the sun above the atmosphere, facing it, in kilolux. */
const SOLAR_CONSTANT_KLX = 133.8;
/** How many clean atmospheres the air of a very clear day amounts to. */
const TURBIDITY = 2.5;
/** Skylight on the ground, as a share of the sunlight there would be with no air. */
const SKY_SHARE = 0.15;
/** Below this the air mass formula and the flat ground lose meaning, in degrees. */
const LOWEST_SUN_DEG = 1;

function sineOf(altitudeDeg: number): number {
  if (!(altitudeDeg >= LOWEST_SUN_DEG && altitudeDeg <= 90)) {
    throw new RangeError(
      `the sun must be ${String(LOWEST_SUN_DEG)} to 90 degrees high, not ${String(altitudeDeg)}`,
    );
  }
  return Math.sin((altitudeDeg * Math.PI) / 180);
}

/** The air that sunlight crosses, relative to a sun overhead: Eq. (LIGHT-1). */
export function airMass(altitudeDeg: number): number {
  return 1 / (sineOf(altitudeDeg) + 0.50572 * (altitudeDeg + 6.07995) ** -1.6364);
}

/** Illuminance from the sun on a surface facing it, in kilolux: Eq. (LIGHT-2). */
export function sunIlluminance(altitudeDeg: number): number {
  const mass = airMass(altitudeDeg);
  const cleanAirExtinction = 1 / (9.9 + 0.043 * mass);
  return SOLAR_CONSTANT_KLX * Math.exp(-cleanAirExtinction * mass * TURBIDITY);
}

/** Illuminance from the whole sky, without the sun, on level ground, in kilolux: Eq. (LIGHT-3). */
export function skyIlluminance(altitudeDeg: number): number {
  return SOLAR_CONSTANT_KLX * SKY_SHARE * sineOf(altitudeDeg);
}

/** Illuminance from the sun and the sky on level ground, in kilolux. */
export function groundIlluminance(altitudeDeg: number): number {
  return sunIlluminance(altitudeDeg) * sineOf(altitudeDeg) + skyIlluminance(altitudeDeg);
}
