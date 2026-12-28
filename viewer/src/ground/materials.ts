/**
 * What the ground is made of: five photographed materials (#62).
 *
 * The photos are by ambientCG, given to the public domain (CC0). A photo gives the pattern and how rough
 * it is; the page's own token gives the mean color, so the ground reflects as much light as before.
 */

/** A material of the ground. */
export interface GroundMaterial {
  /** The material's name at ambientCG. */
  readonly source: string;
  /** What one photo covers, along each side, in meters. */
  readonly sizeM: number;
  /** The mean of the color photo: red, green and blue, as light and not as stored. */
  readonly mean: readonly [red: number, green: number, blue: number];
  /** The roughness that the photo's black and white stand for. */
  readonly roughness: readonly [black: number, white: number];
}

/** The materials in the order of their layers. */
export const LAYERS = ['grass', 'soil', 'concrete', 'asphalt', 'rock'] as const;

export type Layer = (typeof LAYERS)[number];

/**
 * The photo of grass is far smoother than grass is from afar, where one sees into the gaps between its
 * blades. So its roughness starts higher.
 */
export const MATERIALS: Readonly<Record<Layer, GroundMaterial>> = {
  grass: {
    source: 'Grass004',
    sizeM: 1.4,
    mean: [0.127, 0.161, 0.034],
    roughness: [0.75, 1],
  },
  soil: {
    source: 'Ground106',
    sizeM: 2.5,
    mean: [0.192, 0.129, 0.068],
    roughness: [0.6, 1],
  },
  concrete: {
    source: 'Concrete046',
    sizeM: 2.4,
    mean: [0.609, 0.616, 0.487],
    roughness: [0.5, 1],
  },
  asphalt: {
    source: 'Asphalt020L',
    sizeM: 4.6,
    mean: [0.156, 0.159, 0.145],
    roughness: [0.4, 1],
  },
  rock: {
    source: 'Rock030',
    sizeM: 6,
    mean: [0.084, 0.078, 0.066],
    roughness: [0.5, 1],
  },
};

/** The place of `layer` among the layers. */
export function layerIndex(layer: Layer): number {
  return LAYERS.indexOf(layer);
}
