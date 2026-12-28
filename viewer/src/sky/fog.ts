/** Fog that lies on the ground, by name (#64). */

/** From the clearest. */
export const FOG_NAMES = ['none', 'mist', 'fog'] as const;
export type FogName = (typeof FOG_NAMES)[number];

/** How far one sees along the ground in it, in meters: dark things there keep 2% of their contrast. */
const VISIBILITY_M: Readonly<Record<FogName, number>> = {
  none: Infinity,
  mist: 1500,
  fog: 300,
};
/** There is 1/e of it this far above the start, in meters. Below the start it is as at the start. */
export const FOG_HEIGHT_M = 15;

/** The fog called `name`. */
export function fogCalled(name: string): FogName {
  const fog = FOG_NAMES.find((known) => known === name);
  if (fog === undefined) {
    throw new Error(`There is no fog called "${name}". Choose one of: ${FOG_NAMES.join(', ')}.`);
  }
  return fog;
}

/** The share of light that `fog` takes at the ground, per meter: Koschmieder's law. */
export function fogLost(fog: FogName): number {
  return -Math.log(0.02) / VISIBILITY_M[fog];
}

/** How much fog is under a height, as if it were all as dense as on the ground, in meters: Eq. (SKY-5). */
export function fogUnder(heightM: number): number {
  return heightM < 0 ? heightM : FOG_HEIGHT_M * (1 - Math.exp(-heightM / FOG_HEIGHT_M));
}
