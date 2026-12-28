/** How much work goes into a picture: four levels, from a small laptop to a large graphics card (#71). */
import type { CloudQuality } from '../clouds/clouds.ts';
import type { RaisedQuality } from '../downwash/raising.ts';
import type { GroundQuality } from '../ground/ground.ts';
import type { GrassQuality } from '../plants/grass.ts';
import type { TreeQuality } from '../plants/stand.ts';

/** From the least work to the most, as in the menu. */
export const TIERS = ['low', 'medium', 'high', 'ultra'] as const;

export type Tier = (typeof TIERS)[number];

/** What a level asks of the graphics card. */
export interface Quality {
  /**
   * How edges get smooth: not at all, by drawing each from several samples, or by using the pictures
   * before too, which also steadies fine detail.
   */
  readonly edges: 'rough' | 'samples' | 'history';
  /** Samples for each point to find what keeps the sky's light from it; 0 leaves that out. */
  readonly occlusionSamples: number;
  /** Whether the lens spreads a little of the light of bright things. */
  readonly glare: boolean;
  /** Samples for each point to smear what moves while the shutter is open; 0 leaves that out. */
  readonly motionSamples: number;
  /** Samples for each point to blur what the lens is not focused on; 0 leaves that out. */
  readonly focusSamples: number;
  /** Whether a fisheye's picture is larger in red than in blue, as cheap lenses make it. */
  readonly fringes: boolean;
  readonly ground: GroundQuality;
  /** The grass near the camera; none leaves it out. */
  readonly grass: GrassQuality | undefined;
  /** Trees and shrubs; none leaves them out. */
  readonly trees: TreeQuality | undefined;
  /** Clouds and their shadows; none leaves them out, whatever the weather. */
  readonly clouds: CloudQuality | undefined;
  /** The dust and the spray that rotors raise. */
  readonly raised: RaisedQuality;
  /** Points drawn for each point of the page, across and down, at most. */
  readonly maxPixelRatio: number;
  /** Points along each side of a shadow map. */
  readonly shadowPoints: number;
  /** The farthest distance each shadow map covers, in meters, nearest first. */
  readonly shadowEndsM: readonly number[];
}

/** What the page draws with unless it is told otherwise. */
export const USUAL_TIER: Tier = 'high';

/**
 * Each shadow map draws the scene once more, so the lower levels have fewer. The first covers a vehicle
 * that the camera follows and the ground just under it.
 */
const QUALITIES: Readonly<Record<Tier, Quality>> = {
  low: {
    edges: 'rough',
    occlusionSamples: 0,
    glare: false,
    motionSamples: 0,
    focusSamples: 0,
    fringes: false,
    ground: { isVaried: false, slantSamples: 1, terrain: { side: 16, reach: 80 } },
    grass: undefined,
    trees: undefined,
    clouds: undefined,
    raised: { clouds: 16 },
    maxPixelRatio: 1,
    shadowPoints: 1024,
    shadowEndsM: [12],
  },
  medium: {
    edges: 'samples',
    occlusionSamples: 0,
    glare: true,
    motionSamples: 0,
    focusSamples: 0,
    fringes: true,
    ground: { isVaried: true, slantSamples: 4, terrain: { side: 16, reach: 128 } },
    grass: { spacingM: 0.03, reach: 150, levels: 3 },
    trees: { wholeM: 50, reachM: 500 },
    clouds: { coarseness: 4, steps: 32, isSteadied: false },
    raised: { clouds: 24 },
    maxPixelRatio: 1,
    shadowPoints: 1024,
    shadowEndsM: [8, 60],
  },
  high: {
    edges: 'history',
    occlusionSamples: 16,
    glare: true,
    motionSamples: 12,
    focusSamples: 32,
    fringes: true,
    ground: { isVaried: true, slantSamples: 8, terrain: { side: 32, reach: 192 } },
    grass: { spacingM: 0.02, reach: 300, levels: 4 },
    trees: { wholeM: 100, reachM: 1000 },
    clouds: { coarseness: 3, steps: 40, isSteadied: true },
    raised: { clouds: 48 },
    maxPixelRatio: 2,
    shadowPoints: 2048,
    shadowEndsM: [8, 40, 300],
  },
  ultra: {
    edges: 'history',
    occlusionSamples: 24,
    glare: true,
    motionSamples: 24,
    focusSamples: 64,
    fringes: true,
    ground: { isVaried: true, slantSamples: 16, terrain: { side: 32, reach: 300 } },
    grass: { spacingM: 0.016, reach: 500, levels: 4 },
    trees: { wholeM: 180, reachM: 1500 },
    clouds: { coarseness: 2, steps: 64, isSteadied: true },
    raised: { clouds: 96 },
    maxPixelRatio: 2,
    shadowPoints: 4096,
    shadowEndsM: [8, 40, 300],
  },
};

/** What the level called `tier` asks for. */
export function qualityOf(tier: Tier): Quality {
  return QUALITIES[tier];
}

/** The level called `name`. Fails, with the names there are, if there is none. */
export function tierCalled(name: string): Tier {
  const found = TIERS.find((tier) => tier === name);
  if (found === undefined) {
    throw new Error(`There is no quality called "${name}". Choose one of: ${TIERS.join(', ')}.`);
  }
  return found;
}
