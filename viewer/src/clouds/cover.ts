/** How much of the sky is covered with clouds, by name, and where they are (#65). */

/** From the clearest. Weather reports call them so too. */
export const CLOUD_NAMES = ['none', 'few', 'scattered', 'broken'] as const;
export type CloudName = (typeof CLOUD_NAMES)[number];

/** The noise that a place needs to have for the thinnest and for the thickest cloud, 0 to 1. */
const NEEDED: Readonly<Record<CloudName, readonly [number, number]>> = {
  none: [2, 3],
  few: [0.5, 0.66],
  scattered: [0.42, 0.58],
  broken: [0.31, 0.5],
};

/** The bottom of the clouds, above the start, and from there to the top of the highest, in meters. */
export const BASE_M = 1400;
export const DEPTH_M = 1100;
/** The share of light that the thickest cloud takes in a meter. */
export const LOST = 0.04;

/** The clouds called `name`. */
export function cloudsCalled(name: string): CloudName {
  const clouds = CLOUD_NAMES.find((known) => known === name);
  if (clouds === undefined) {
    throw new Error(
      `There are no clouds called "${name}". Choose one of: ${CLOUD_NAMES.join(', ')}.`,
    );
  }
  return clouds;
}

/** What the noise has to be for a place to have clouds: the least, and the one for the thickest. */
export function neededFor(clouds: CloudName): readonly [number, number] {
  return NEEDED[clouds];
}
