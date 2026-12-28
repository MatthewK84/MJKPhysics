/** The sun as a lamp whose shadows are sharp nearby and reach as far as the quality has them. */
import { CSMShadowNode } from 'three/addons/csm/CSMShadowNode.js';
import { positionWorld, renderGroup, uniform, vec3 } from 'three/tsl';
import { Color, DirectionalLight, Node, Vector3 } from 'three/webgpu';

import type { RenderVector } from '../frames.ts';
import type { Quality } from '../quality/tiers.ts';
import { cascadeShares } from './cascades.ts';
import { luminance, colorOf } from '../sky/color.ts';
import type { Rgb } from '../sky/color.ts';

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
  /** Has it shine from the direction `sun`, casting `sunKlx` on what faces it. */
  readonly shine: (sun: RenderVector, sunKlx: Rgb) => void;
  /** Has only a share of its light come through to a place, as clouds do. */
  readonly shade: (shareAt: (place: Node<'vec3'>) => Node<'float'>) => void;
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

/** Builds the sun's lamp, which gives no light yet. */
export function buildSunlight({
  shadowPoints,
  shadowEndsM,
}: Pick<Quality, 'shadowPoints' | 'shadowEndsM'>): Sunlight {
  const lamp = new DirectionalLight(new Color(1, 1, 1), 0);
  lamp.castShadow = true;
  lamp.shadow.mapSize.set(shadowPoints, shadowPoints);
  lamp.shadow.camera.near = 0.1;
  lamp.shadow.camera.far = MAP_DEPTH_M;
  lamp.shadow.bias = -BIAS_M / MAP_DEPTH_M;
  const cascades = new CSMShadowNode(lamp, {
    cascades: shadowEndsM.length,
    maxFar: Math.max(...shadowEndsM),
    mode: 'custom',
    lightMargin: MARGIN_M,
    customSplitsCallback: (_count, _near, far, shares): void => {
      shares.push(...cascadeShares(shadowEndsM, far));
    },
  });
  cascades.fade = true;
  lamp.shadow.shadowNode = asNode(cascades);
  // What three.js would work out from the lamp. It has to be in this group: three.js leaves the numbers of its
  // usual one as they are for things that have not changed themselves.
  const light = uniform(new Vector3())
    .setGroup(renderGroup)
    .onRenderUpdate(() => {
      const { r, g, b } = lamp.color;
      return new Vector3(r, g, b).multiplyScalar(lamp.intensity);
    });
  return {
    lamp,
    shade: (shareAt): void => {
      Object.assign(lamp, { colorNode: vec3(light).mul(shareAt(positionWorld)) });
    },
    shine: (sun, sunKlx): void => {
      const klx = luminance(sunKlx);
      lamp.position.set(...sun);
      lamp.color.setRGB(...colorOf((channel) => sunKlx[channel] / klx));
      lamp.intensity = klx;
    },
    refit: (): void => {
      // Before the first picture there is nothing to fit: the maps are made with it.
      if (cascades.mainFrustum !== null) {
        cascades.updateFrustums();
      }
    },
  };
}
