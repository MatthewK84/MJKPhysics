/** Published formulas for daylight, to compare the viewer's sky with. The book's Daylight page has both. */

/** The air that sunlight crosses, relative to a sun overhead: Eq. (LIGHT-1). */
export function airMass(altitudeDeg: number): number {
  const sine = Math.sin((altitudeDeg * Math.PI) / 180);
  return 1 / (sine + 0.50572 * (altitudeDeg + 6.07995) ** -1.6364);
}

/** Illuminance from the sun on a surface facing it on a very clear day, in kilolux: Eq. (LIGHT-2). */
export function standardSunKlx(altitudeDeg: number): number {
  const mass = airMass(altitudeDeg);
  return 133.8 * Math.exp((-2.5 * mass) / (9.9 + 0.043 * mass));
}

/** Illuminance from a very clear sky on level ground, in kilolux: Eq. (LIGHT-3). */
export function standardSkyKlx(altitudeDeg: number): number {
  return 133.8 * 0.15 * Math.sin((altitudeDeg * Math.PI) / 180);
}
