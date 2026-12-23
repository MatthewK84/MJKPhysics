/** The sky: three.js's clear-sky model, at the brightness of `daylight.ts`. */
import { SkyMesh } from 'three/addons/objects/SkyMesh.js';
import { luminance, min, mix, vec3, vec4 } from 'three/tsl';
import {
  CircleGeometry,
  Color,
  Mesh,
  MeshBasicNodeMaterial,
  PMREMGenerator,
  Scene,
} from 'three/webgpu';
import type { Node, Texture, WebGPURenderer } from 'three/webgpu';

import type { RenderVector } from '../frames.ts';
import { groundIlluminance, skyIlluminance } from './daylight.ts';
import { SKY, fitSky, horizonColor } from './sky-model.ts';
import type { SkyFit } from './sky-model.ts';

/** Half the size of the box the sky is drawn on, in meters. It is drawn behind everything. */
const SKY_REACH_M = 4000;
/** The brightest a pixel gets, in kcd/m². The sun's disk is brighter than the buffers can hold. */
const BRIGHTEST = 10_000;
/** The widest ground in the picture that lights the scene, in meters. */
const GROUND_REACH_M = 4000;

/** The model's sky in kcd/m², corrected by `fit`. */
function skyMesh(sun: RenderVector, { scale, colorfulness }: SkyFit, showSun: boolean): SkyMesh {
  const sky = new SkyMesh();
  sky.scale.setScalar(SKY_REACH_M);
  sky.frustumCulled = false;
  sky.turbidity.value = SKY.turbidity;
  sky.rayleigh.value = SKY.rayleigh;
  sky.mieCoefficient.value = SKY.mie;
  sky.mieDirectionalG.value = SKY.mieForward;
  sky.cloudCoverage.value = 0;
  sky.showSunDisc.value = showSun ? 1 : 0;
  sky.sunPosition.value.set(...sun);
  const { colorNode } = sky.material;
  if (colorNode === null) {
    throw new Error('the sky of three.js has no color to correct');
  }
  const color = vec4(colorNode as Node<'vec4'>).rgb;
  const corrected = mix(vec3(luminance(color)), color, colorfulness).mul(scale);
  sky.material.colorNode = min(corrected, BRIGHTEST);
  return sky;
}

/**
 * The sky as it is looked at: as bright as the light it casts, but in the model's own blue. The
 * color of measured skylight, right for the light, would look overcast here.
 */
function visibleFit(sun: RenderVector, altitudeDeg: number): SkyFit {
  return { ...fitSky(sun, skyIlluminance(altitudeDeg)), colorfulness: 1 };
}

/** Builds the sky to look at, with the sun `altitudeDeg` high in direction `sun`. */
export function buildSky(sun: RenderVector, altitudeDeg: number): SkyMesh {
  return skyMesh(sun, visibleFit(sun, altitudeDeg), true);
}

/** The color of the horizon, in kcd/m²: what distant ground fades to. */
export function hazeColor(sun: RenderVector, altitudeDeg: number): Color {
  return new Color(...horizonColor(sun, visibleFit(sun, altitudeDeg)));
}

/**
 * Pictures the sky, over sunlit ground of the color `ground`, as the light it casts on everything.
 * The sun's own light is a lamp of its own, which casts shadows, so its disk is left out.
 */
export function skyLight(
  renderer: WebGPURenderer,
  sun: RenderVector,
  altitudeDeg: number,
  ground: Color,
): Texture {
  // Light falling on a matte surface leaves it in all directions: luminance = color × lux / π.
  const lit = ground.clone().multiplyScalar(groundIlluminance(altitudeDeg) / Math.PI);
  const floor = new Mesh(
    new CircleGeometry(GROUND_REACH_M),
    new MeshBasicNodeMaterial({ color: lit }),
  );
  floor.rotation.x = -Math.PI / 2;
  floor.position.y = -1;
  const scene = new Scene();
  scene.add(skyMesh(sun, fitSky(sun, skyIlluminance(altitudeDeg)), false), floor);
  const generator = new PMREMGenerator(renderer);
  const { texture } = generator.fromScene(scene, 0, 0.1, 2 * GROUND_REACH_M);
  generator.dispose();
  return texture;
}
