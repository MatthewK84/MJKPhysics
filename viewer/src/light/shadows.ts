/** The sun as a lamp whose shadows are sharp nearby and reach 300 m. */
import { CSMShadowNode } from 'three/addons/csm/CSMShadowNode.js';
import { Color, DirectionalLight, Node } from 'three/webgpu';

import type { RenderVector } from '../frames.ts';
import { CASCADE_ENDS_M, cascadeShares } from './cascades.ts';
import { sunIlluminance } from './daylight.ts';
import { sunColor } from './sky-model.ts';

/** Points along each side of a shadow map. */
const MAP_SIZE = 2048;
/** Shadow casters this far outside the picture, toward the sun, still count, in meters. */
const MARGIN_M = 50;
/** The depth of a shadow map, in meters: the longest cascade seen edge on, and the margin. */
const MAP_DEPTH_M = 600;
/**
 * How much nearer the sun something must be to cast a shadow, in meters; two and three times that in
 * the farther maps. Less draws stripes on surfaces in low sun, more lets light through thin parts.
 */
const BIAS_M = 0.01;

/** The sun's lamp and its shadows. */
export interface Sunlight {
  readonly lamp: DirectionalLight;
  /** Fits the shadow maps to the camera again. Call it when the camera's shape changes. */
  readonly refit: () => void;
}

/**
 * `value` as a node. three.js declares its shadow nodes in a way that the linter can't follow to
 * the class of nodes, so the check is made here, when the page starts.
 */
function asNode(value: unknown): Node {
  if (!(value instanceof Node)) {
    throw new TypeError('a shadow of three.js is no longer a node');
  }
  return value;
}

/** Builds the sun, `altitudeDeg` high in direction `sun`. */
export function buildSunlight(sun: RenderVector, altitudeDeg: number): Sunlight {
  const lamp = new DirectionalLight(new Color(...sunColor(sun)), sunIlluminance(altitudeDeg));
  lamp.position.set(...sun);
  lamp.castShadow = true;
  lamp.shadow.mapSize.set(MAP_SIZE, MAP_SIZE);
  lamp.shadow.camera.near = 0.1;
  lamp.shadow.camera.far = MAP_DEPTH_M;
  lamp.shadow.bias = -BIAS_M / MAP_DEPTH_M;
  const cascades = new CSMShadowNode(lamp, {
    cascades: CASCADE_ENDS_M.length,
    maxFar: Math.max(...CASCADE_ENDS_M),
    mode: 'custom',
    lightMargin: MARGIN_M,
    customSplitsCallback: (_count, _near, far, shares): void => {
      shares.push(...cascadeShares(far));
    },
  });
  cascades.fade = true;
  lamp.shadow.shadowNode = asNode(cascades);
  return {
    lamp,
    refit: (): void => {
      // Before the first picture there is nothing to fit: the maps are made with it.
      if (cascades.mainFrustum !== null) {
        cascades.updateFrustums();
      }
    },
  };
}
